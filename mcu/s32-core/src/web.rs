//! Minimal zero-heap 2-slot TCP + HTTP/JSON server for S32flex management.
//!
//! RAM discipline:
//! - `index.html.gz` is streamed directly from `.rodata` (0 B RAM).
//! - One immutable `/api/state` snapshot held by at most 1 TCP slot (`503 Busy` on 2nd).
//! - Single 512 B HTTP request reassembly buffer.
//! - 2 TCP slots (`Connection: close`, single-flight MSS 1,024 B).

use crate::app::MuteState;
use crate::config::{ClockMode, DeviceConfig, IpMode, PortPolicy, PrimaryProto};
use crate::fpga::{FpgaPort, LinkStatus, Port, TxSubmit, MAX_FRAME};
use crate::gain::{GAIN_MAX_DB, GAIN_MIN_DB};
use crate::net::{send_padded, NetStack};
use crate::ptp::PtpRole;
use crate::smart_port::{ipv4_header_checksum, EffectivePortRole, ETHERTYPE_IPV4};

pub const INDEX_HTML_GZ: &[u8] = include_bytes!("index.html.gz");

pub const TCP_MSS: usize = 1024;
const TCP_SLOTS: usize = 2;
const STATE_BUF_LEN: usize = 1024;
const REQ_BUF_LEN: usize = 512;
const RESP_SMALL_LEN: usize = 128;
const TCP_RETX_MS: u32 = 400;
const TCP_IDLE_MS: u32 = 5_000;
const TCP_MAX_RETRIES: u8 = 4;

const TCP_FIN: u8 = 0x01;
const TCP_SYN: u8 = 0x02;
const TCP_RST: u8 = 0x04;
const TCP_PSH: u8 = 0x08;
const TCP_ACK: u8 = 0x10;

#[derive(Clone, Copy, Debug)]
pub struct WebSnapshot {
    pub cfg: DeviceConfig,
    pub role: EffectivePortRole,
    pub links: LinkStatus,
    pub ip: [u8; 4],
    pub mask: [u8; 4],
    pub gw: [u8; 4],
    pub mac: [u8; 6],
    pub mute: MuteState,
    pub pll_locked: bool,
    pub ptp_role: PtpRole,
    pub aes50_ok: bool,
    pub saved: bool,
    pub save_ok: bool,
    pub cfg_seq: u32,
    pub gains: [i8; 32],
    pub phantom: u32,
    pub aes67_counts: (u32, u32, u32),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ConfigApplyResult {
    pub applied: bool,
    pub saved: bool,
    pub deferred: bool,
    pub save_ok: bool,
}

pub trait WebCallbacks {
    fn snapshot(&self) -> WebSnapshot;
    fn apply_config(&mut self, cfg: DeviceConfig) -> ConfigApplyResult;
    fn set_preamp(&mut self, ch: u8, gain_db: Option<i8>, phantom: Option<bool>) -> Result<(), ()>;
    fn schedule_reboot(&mut self);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TcpState {
    Closed,
    SynRcvd,
    Established,
    Sending,
    FinWait,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BodySource {
    None,
    IndexGz,
    StateBuf,
    Static(&'static [u8]),
    SmallBuf,
}

#[derive(Clone, Copy, Debug)]
struct TcpSlot {
    state: TcpState,
    peer_ip: [u8; 4],
    peer_mac: [u8; 6],
    peer_port: u16,
    peer_rx_port: Port,
    snd_una: u32,
    snd_nxt: u32,
    rcv_nxt: u32,
    last_tx_ms: u32,
    last_rx_ms: u32,
    retries: u8,
    hdr_buf: [u8; 160],
    hdr_len: u16,
    body_src: BodySource,
    body_len: u32,
    small_buf: [u8; RESP_SMALL_LEN],
    small_len: u8,
    sent_off: u32,
    in_flight_len: u16,
    fin_sent: bool,
    ack_pending: bool,
}

impl TcpSlot {
    const EMPTY: Self = Self {
        state: TcpState::Closed,
        peer_ip: [0; 4],
        peer_mac: [0; 6],
        peer_port: 0,
        peer_rx_port: Port::A,
        snd_una: 0,
        snd_nxt: 0,
        rcv_nxt: 0,
        last_tx_ms: 0,
        last_rx_ms: 0,
        retries: 0,
        hdr_buf: [0; 160],
        hdr_len: 0,
        body_src: BodySource::None,
        body_len: 0,
        small_buf: [0; RESP_SMALL_LEN],
        small_len: 0,
        sent_off: 0,
        in_flight_len: 0,
        fin_sent: false,
        ack_pending: false,
    };

    fn total_resp_len(&self) -> u32 {
        u32::from(self.hdr_len) + self.body_len
    }
}

pub struct WebServer {
    slots: [TcpSlot; TCP_SLOTS],
    state_snapshot: Option<WebSnapshot>,
    state_owner: Option<u8>,
    req_buf: [u8; REQ_BUF_LEN],
    req_len: u16,
    req_owner: Option<u8>,
    isn_counter: u32,
}

impl WebServer {
    pub const fn new() -> Self {
        Self {
            slots: [TcpSlot::EMPTY; TCP_SLOTS],
            state_snapshot: None,
            state_owner: None,
            req_buf: [0; REQ_BUF_LEN],
            req_len: 0,
            req_owner: None,
            isn_counter: 0x1357_2468,
        }
    }

    pub fn reset(&mut self) {
        self.slots = [TcpSlot::EMPTY; TCP_SLOTS];
        self.state_owner = None;
        self.req_owner = None;
        self.req_len = 0;
        self.state_snapshot = None;
    }

    fn close_slot(&mut self, idx: usize) {
        self.slots[idx].state = TcpState::Closed;
        self.slots[idx].ack_pending = false;
        if self.state_owner == Some(idx as u8) {
            self.state_owner = None;
            self.state_snapshot = None;
        }
        if self.req_owner == Some(idx as u8) {
            self.req_owner = None;
            self.req_len = 0;
        }
    }

    /// Poll active TCP connections for retransmits and idle expiry.
    pub fn poll<F: FpgaPort>(
        &mut self,
        now_ms: u32,
        our_mac: [u8; 6],
        our_ip: [u8; 4],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        if our_ip == [0; 4] {
            return;
        }
        for idx in 0..TCP_SLOTS {
            let st = self.slots[idx].state;
            if st == TcpState::Closed {
                continue;
            }
            if now_ms.wrapping_sub(self.slots[idx].last_rx_ms) >= TCP_IDLE_MS {
                self.close_slot(idx);
                continue;
            }
            if st == TcpState::Established && self.slots[idx].ack_pending {
                self.send_pure_ack(idx, our_mac, our_ip, role, fpga, tx_buf);
                continue;
            }
            if matches!(st, TcpState::SynRcvd | TcpState::Sending | TcpState::FinWait)
                && now_ms.wrapping_sub(self.slots[idx].last_tx_ms) >= TCP_RETX_MS
            {
                if self.slots[idx].retries >= TCP_MAX_RETRIES {
                    self.close_slot(idx);
                    continue;
                }
                let res = match st {
                    TcpState::SynRcvd => {
                        self.send_tcp_ctrl(idx, TCP_SYN | TCP_ACK, true, our_mac, our_ip, role, fpga, tx_buf)
                    }
                    TcpState::Sending => {
                        self.send_current_chunk(idx, our_mac, our_ip, role, fpga, tx_buf)
                    }
                    TcpState::FinWait => {
                        self.send_tcp_ctrl(idx, TCP_FIN | TCP_ACK, false, our_mac, our_ip, role, fpga, tx_buf)
                    }
                    _ => TxSubmit::Aborted,
                };
                if res == TxSubmit::Sent {
                    self.slots[idx].retries += 1;
                    self.slots[idx].last_tx_ms = now_ms;
                }
            }
        }
    }

    /// Handle an incoming TCP segment destined for port 80.
    #[allow(clippy::too_many_arguments)]
    pub fn on_tcp<F: FpgaPort, C: WebCallbacks>(
        &mut self,
        now_ms: u32,
        our_mac: [u8; 6],
        our_ip: [u8; 4],
        src_mac: [u8; 6],
        src_ip: [u8; 4],
        rx_port: Port,
        tcp: &[u8],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
        cb: &mut C,
    ) {
        if tcp.len() < 20 {
            return;
        }
        let src_port = u16::from_be_bytes([tcp[0], tcp[1]]);
        let seq = u32::from_be_bytes([tcp[4], tcp[5], tcp[6], tcp[7]]);
        let ack = u32::from_be_bytes([tcp[8], tcp[9], tcp[10], tcp[11]]);
        let data_off = usize::from((tcp[12] >> 4) & 0x0F) * 4;
        let flags = tcp[13];
        if data_off < 20 || data_off > tcp.len() {
            return;
        }
        let payload = &tcp[data_off..];

        let mut found = None;
        for i in 0..TCP_SLOTS {
            if self.slots[i].state != TcpState::Closed
                && self.slots[i].peer_ip == src_ip
                && self.slots[i].peer_port == src_port
            {
                found = Some(i);
                break;
            }
        }

        if (flags & TCP_RST) != 0 {
            if let Some(idx) = found {
                self.close_slot(idx);
            }
            return;
        }

        if (flags & TCP_SYN) != 0 && (flags & TCP_ACK) == 0 {
            let idx = match found {
                Some(i) => {
                    self.close_slot(i);
                    i
                }
                None => match (0..TCP_SLOTS).find(|&i| self.slots[i].state == TcpState::Closed) {
                    Some(i) => i,
                    None => {
                        send_raw_rst(our_mac, our_ip, src_mac, src_ip, src_port, seq.wrapping_add(1), role, rx_port, fpga, tx_buf);
                        return;
                    }
                },
            };
            self.isn_counter = self.isn_counter.wrapping_add(0x0101_0101);
            let mut s = TcpSlot::EMPTY;
            s.state = TcpState::SynRcvd;
            s.peer_ip = src_ip;
            s.peer_mac = src_mac;
            s.peer_port = src_port;
            s.peer_rx_port = rx_port;
            s.snd_una = self.isn_counter;
            s.snd_nxt = self.isn_counter.wrapping_add(1);
            s.rcv_nxt = seq.wrapping_add(1);
            s.last_tx_ms = now_ms;
            s.last_rx_ms = now_ms;
            self.slots[idx] = s;
            self.send_tcp_ctrl(idx, TCP_SYN | TCP_ACK, true, our_mac, our_ip, role, fpga, tx_buf);
            return;
        }

        let Some(idx) = found else {
            return;
        };
        self.slots[idx].last_rx_ms = now_ms;
        self.slots[idx].peer_mac = src_mac;
        self.slots[idx].peer_rx_port = rx_port;

        match self.slots[idx].state {
            TcpState::SynRcvd => {
                if (flags & TCP_ACK) != 0 && ack == self.slots[idx].snd_nxt {
                    self.slots[idx].snd_una = ack;
                    self.slots[idx].retries = 0;
                    self.slots[idx].state = TcpState::Established;
                    if !payload.is_empty() {
                        if seq == self.slots[idx].rcv_nxt {
                            self.handle_http_bytes(idx, now_ms, payload, our_mac, our_ip, role, fpga, tx_buf, cb);
                        } else {
                            self.send_pure_ack(idx, our_mac, our_ip, role, fpga, tx_buf);
                        }
                    }
                }
            }
            TcpState::Established => {
                if !payload.is_empty() {
                    if seq == self.slots[idx].rcv_nxt {
                        self.handle_http_bytes(idx, now_ms, payload, our_mac, our_ip, role, fpga, tx_buf, cb);
                    } else {
                        self.send_pure_ack(idx, our_mac, our_ip, role, fpga, tx_buf);
                    }
                } else if (flags & TCP_FIN) != 0 {
                    if seq == self.slots[idx].rcv_nxt {
                        self.slots[idx].rcv_nxt = self.slots[idx].rcv_nxt.wrapping_add(1);
                        let _ = self.send_tcp_ctrl(idx, TCP_FIN | TCP_ACK, false, our_mac, our_ip, role, fpga, tx_buf);
                        self.close_slot(idx);
                    } else {
                        self.send_pure_ack(idx, our_mac, our_ip, role, fpga, tx_buf);
                    }
                }
            }
            TcpState::Sending => {
                if (flags & TCP_ACK) != 0 && ack == self.slots[idx].snd_nxt {
                    self.slots[idx].snd_una = ack;
                    self.slots[idx].retries = 0;
                    self.slots[idx].sent_off += u32::from(self.slots[idx].in_flight_len);
                    self.slots[idx].in_flight_len = 0;
                    if self.slots[idx].fin_sent {
                        self.close_slot(idx);
                    } else if self.slots[idx].sent_off >= self.slots[idx].total_resp_len() {
                        self.slots[idx].state = TcpState::FinWait;
                        self.slots[idx].fin_sent = true;
                        self.slots[idx].snd_nxt = self.slots[idx].snd_una.wrapping_add(1);
                        self.slots[idx].last_tx_ms = now_ms;
                        self.send_tcp_ctrl(idx, TCP_FIN | TCP_ACK, false, our_mac, our_ip, role, fpga, tx_buf);
                    } else {
                        self.slots[idx].last_tx_ms = now_ms;
                        self.send_current_chunk(idx, our_mac, our_ip, role, fpga, tx_buf);
                    }
                }
            }
            TcpState::FinWait => {
                if (flags & TCP_ACK) != 0 && ack == self.slots[idx].snd_nxt {
                    self.close_slot(idx);
                } else if (flags & TCP_FIN) != 0 {
                    self.slots[idx].rcv_nxt = self.slots[idx].rcv_nxt.wrapping_add(1);
                    self.send_tcp_ctrl(idx, TCP_ACK, false, our_mac, our_ip, role, fpga, tx_buf);
                    self.close_slot(idx);
                }
            }
            TcpState::Closed => {}
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_http_bytes<F: FpgaPort, C: WebCallbacks>(
        &mut self,
        idx: usize,
        now_ms: u32,
        payload: &[u8],
        our_mac: [u8; 6],
        our_ip: [u8; 4],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
        cb: &mut C,
    ) {
        self.slots[idx].rcv_nxt = self.slots[idx].rcv_nxt.wrapping_add(payload.len() as u32);
        if self.req_owner.is_some() && self.req_owner != Some(idx as u8) {
            self.start_static_resp(idx, "503 Service Unavailable", "application/json", b"{\"error\":\"busy\"}", now_ms, our_mac, our_ip, role, fpga, tx_buf);
            return;
        }
        self.req_owner = Some(idx as u8);
        let avail = REQ_BUF_LEN.saturating_sub(usize::from(self.req_len));
        let take = payload.len().min(avail);
        let cur = usize::from(self.req_len);
        self.req_buf[cur..cur + take].copy_from_slice(&payload[..take]);
        self.req_len = (cur + take) as u16;

        let req_len = usize::from(self.req_len);
        let Some(hdr_end) = find_bytes(&self.req_buf[..req_len], b"\r\n\r\n") else {
            if req_len >= REQ_BUF_LEN {
                self.req_owner = None;
                self.req_len = 0;
                self.start_static_resp(idx, "400 Bad Request", "application/json", b"{\"error\":\"req_too_large\"}", now_ms, our_mac, our_ip, role, fpga, tx_buf);
            } else {
                self.send_pure_ack(idx, our_mac, our_ip, role, fpga, tx_buf);
            }
            return;
        };

        let body_off = hdr_end + 4;
        let content_len = match parse_content_length(&self.req_buf[..hdr_end]) {
            ContentLength::Missing => 0usize,
            ContentLength::Valid(n) => n,
            ContentLength::Malformed => {
                self.req_owner = None;
                self.req_len = 0;
                self.start_static_resp(idx, "400 Bad Request", "application/json", b"{\"error\":\"bad_content_length\"}", now_ms, our_mac, our_ip, role, fpga, tx_buf);
                return;
            }
            ContentLength::Overflow => {
                self.req_owner = None;
                self.req_len = 0;
                self.start_static_resp(idx, "413 Payload Too Large", "application/json", b"{\"error\":\"body_too_large\"}", now_ms, our_mac, our_ip, role, fpga, tx_buf);
                return;
            }
        };
        if content_len > REQ_BUF_LEN.saturating_sub(body_off) {
            self.req_owner = None;
            self.req_len = 0;
            self.start_static_resp(idx, "413 Payload Too Large", "application/json", b"{\"error\":\"body_too_large\"}", now_ms, our_mac, our_ip, role, fpga, tx_buf);
            return;
        }
        let body_end = body_off + content_len;
        if req_len < body_end {
            self.send_pure_ack(idx, our_mac, our_ip, role, fpga, tx_buf);
            return;
        }

        enum HttpAction {
            Index,
            State,
            Config(Result<DeviceConfig, ()>),
            Preamp(Result<(u8, Option<i8>, Option<bool>), (&'static str, &'static [u8])>),
            Reboot,
            NotFound,
        }

        let action = {
            let req = &self.req_buf[..req_len];
            let req_line_end = find_bytes(&req[..hdr_end], b"\r\n").unwrap_or(hdr_end);
            let req_line = &req[..req_line_end];
            let body = &req[body_off..body_end];
            if req_line.starts_with(b"GET / ") || req_line.starts_with(b"GET /index.html ") {
                HttpAction::Index
            } else if req_line.starts_with(b"GET /api/state ") {
                HttpAction::State
            } else if req_line.starts_with(b"POST /api/config ") {
                HttpAction::Config(parse_config_patch(body, cb.snapshot().cfg))
            } else if req_line.starts_with(b"POST /api/preamp ") {
                if cb.snapshot().cfg.primary_proto != PrimaryProto::Aes67 {
                    HttpAction::Preamp(Err(("409 Conflict", b"{\"error\":\"readonly_primary\"}")))
                } else if let Some(ch) =
                    json_get_u32(body, b"ch").and_then(|v| (v < 32).then_some(v as u8))
                {
                    let gain = match json_get_i32(body, b"gain") {
                        Some(g) if g >= i32::from(GAIN_MIN_DB) && g <= i32::from(GAIN_MAX_DB) => {
                            Ok(Some(g as i8))
                        }
                        Some(_) => Err(("400 Bad Request", b"{\"error\":\"bad_gain\"}" as &[u8])),
                        None => Ok(None),
                    };
                    match gain {
                        Err(e) => HttpAction::Preamp(Err(e)),
                        Ok(g) => {
                            let phantom = json_get_bool(body, b"phantom");
                            if g.is_none() && phantom.is_none() {
                                HttpAction::Preamp(Err(("400 Bad Request", b"{\"error\":\"empty\"}")))
                            } else {
                                HttpAction::Preamp(Ok((ch, g, phantom)))
                            }
                        }
                    }
                } else {
                    HttpAction::Preamp(Err(("400 Bad Request", b"{\"error\":\"bad_ch\"}")))
                }
            } else if req_line.starts_with(b"POST /api/reboot ") {
                HttpAction::Reboot
            } else {
                HttpAction::NotFound
            }
        };

        self.req_owner = None;
        self.req_len = 0;

        match action {
            HttpAction::Index => {
                let hlen = build_http_header(
                    &mut self.slots[idx].hdr_buf,
                    "200 OK",
                    "text/html; charset=utf-8",
                    Some("gzip"),
                    INDEX_HTML_GZ.len(),
                );
                self.slots[idx].hdr_len = hlen as u16;
                self.slots[idx].body_src = BodySource::IndexGz;
                self.slots[idx].body_len = INDEX_HTML_GZ.len() as u32;
                self.begin_sending(idx, now_ms, our_mac, our_ip, role, fpga, tx_buf);
            }
            HttpAction::State => {
                if self.state_owner.is_some() && self.state_owner != Some(idx as u8) {
                    self.start_static_resp(idx, "503 Service Unavailable", "application/json", b"{\"error\":\"busy\"}", now_ms, our_mac, our_ip, role, fpga, tx_buf);
                    return;
                }
                self.state_snapshot = Some(cb.snapshot());
                self.state_owner = Some(idx as u8);
                self.slots[idx].body_src = BodySource::StateBuf;
                self.begin_sending(idx, now_ms, our_mac, our_ip, role, fpga, tx_buf);
            }
            HttpAction::Config(Ok(new_cfg)) => {
                let res = cb.apply_config(new_cfg);
                let mut w = JsonBuf::new(&mut self.slots[idx].small_buf);
                w.str("{\"applied\":");
                w.bool(res.applied);
                w.str(",\"saved\":");
                w.bool(res.saved);
                w.str(",\"deferred\":");
                w.bool(res.deferred);
                w.str(",\"save_ok\":");
                w.bool(res.save_ok);
                w.str("}");
                let n = w.pos;
                self.start_small_resp(idx, "200 OK", n, now_ms, our_mac, our_ip, role, fpga, tx_buf);
            }
            HttpAction::Config(Err(())) => {
                self.start_static_resp(idx, "400 Bad Request", "application/json", b"{\"error\":\"invalid_config\"}", now_ms, our_mac, our_ip, role, fpga, tx_buf);
            }
            HttpAction::Preamp(Ok((ch, gain, phantom))) => match cb.set_preamp(ch, gain, phantom) {
                Ok(()) => self.start_static_resp(idx, "200 OK", "application/json", b"{\"ok\":true}", now_ms, our_mac, our_ip, role, fpga, tx_buf),
                Err(()) => self.start_static_resp(idx, "409 Conflict", "application/json", b"{\"error\":\"readonly_primary\"}", now_ms, our_mac, our_ip, role, fpga, tx_buf),
            },
            HttpAction::Preamp(Err((status, err_body))) => {
                self.start_static_resp(idx, status, "application/json", err_body, now_ms, our_mac, our_ip, role, fpga, tx_buf);
            }
            HttpAction::Reboot => {
                cb.schedule_reboot();
                self.start_static_resp(idx, "200 OK", "application/json", b"{\"rebooting\":true}", now_ms, our_mac, our_ip, role, fpga, tx_buf);
            }
            HttpAction::NotFound => {
                self.start_static_resp(idx, "404 Not Found", "application/json", b"{\"error\":\"not_found\"}", now_ms, our_mac, our_ip, role, fpga, tx_buf);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn start_static_resp<F: FpgaPort>(
        &mut self,
        idx: usize,
        status: &str,
        ctype: &str,
        body: &'static [u8],
        now_ms: u32,
        our_mac: [u8; 6],
        our_ip: [u8; 4],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        let hlen = build_http_header(&mut self.slots[idx].hdr_buf, status, ctype, None, body.len());
        self.slots[idx].hdr_len = hlen as u16;
        self.slots[idx].body_src = BodySource::Static(body);
        self.slots[idx].body_len = body.len() as u32;
        self.begin_sending(idx, now_ms, our_mac, our_ip, role, fpga, tx_buf);
    }

    #[allow(clippy::too_many_arguments)]
    fn start_small_resp<F: FpgaPort>(
        &mut self,
        idx: usize,
        status: &str,
        small_len: usize,
        now_ms: u32,
        our_mac: [u8; 6],
        our_ip: [u8; 4],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        let hlen = build_http_header(&mut self.slots[idx].hdr_buf, status, "application/json", None, small_len);
        self.slots[idx].hdr_len = hlen as u16;
        self.slots[idx].body_src = BodySource::SmallBuf;
        self.slots[idx].small_len = small_len as u8;
        self.slots[idx].body_len = small_len as u32;
        self.begin_sending(idx, now_ms, our_mac, our_ip, role, fpga, tx_buf);
    }

    #[allow(clippy::too_many_arguments)]
    fn begin_sending<F: FpgaPort>(
        &mut self,
        idx: usize,
        now_ms: u32,
        our_mac: [u8; 6],
        our_ip: [u8; 4],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        self.slots[idx].state = TcpState::Sending;
        self.slots[idx].sent_off = 0;
        self.slots[idx].in_flight_len = 0;
        self.slots[idx].fin_sent = false;
        self.slots[idx].ack_pending = false;
        self.slots[idx].retries = 0;
        self.slots[idx].last_tx_ms = now_ms;
        let _ = self.send_current_chunk(idx, our_mac, our_ip, role, fpga, tx_buf);
    }

    fn send_current_chunk<F: FpgaPort>(
        &mut self,
        idx: usize,
        our_mac: [u8; 6],
        our_ip: [u8; 4],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) -> TxSubmit {
        // Keep exactly the same response through retransmits. Render once per
        // send in the tail of the TX buffer, beyond even the longest HTTP header.
        const STATE_START: usize = MAX_FRAME - STATE_BUF_LEN;
        const _: () = assert!(STATE_START >= 54 + 160);
        if self.slots[idx].body_src == BodySource::StateBuf {
            let Some(snap) = self.state_snapshot.as_ref() else { return TxSubmit::Aborted };
            let len = render_state_json(snap, (&mut tx_buf[STATE_START..]).try_into().unwrap());
            let s = &mut self.slots[idx];
            s.body_len = len as u32;
            s.hdr_len = build_http_header(&mut s.hdr_buf, "200 OK", "application/json", None, len) as u16;
        }
        let s = &self.slots[idx];
        let total = s.total_resp_len();
        let off = s.sent_off;
        let rem = total.saturating_sub(off);
        let chunk_len = (rem as usize).min(TCP_MSS);
        let is_last = off + chunk_len as u32 >= total;
        let flags = TCP_ACK | TCP_PSH | if is_last { TCP_FIN } else { 0 };

        let hdr_len = u32::from(s.hdr_len);
        let data_off = 14 + 20 + 20;
        let mut written = 0usize;
        while written < chunk_len {
            let pos = off + written as u32;
            let dst = &mut tx_buf[data_off + written..data_off + chunk_len];
            if pos < hdr_len {
                let start = pos as usize;
                let n = (hdr_len as usize - start).min(dst.len());
                dst[..n].copy_from_slice(&s.hdr_buf[start..start + n]);
                written += n;
            } else {
                let bpos = (pos - hdr_len) as usize;
                let src_slice: &[u8] = match s.body_src {
                    BodySource::None => &[],
                    BodySource::IndexGz => INDEX_HTML_GZ,
                    BodySource::StateBuf => {
                        let n = (s.body_len as usize - bpos).min(dst.len());
                        tx_buf.copy_within(STATE_START + bpos..STATE_START + bpos + n, data_off + written);
                        written += n;
                        continue;
                    }
                    BodySource::Static(b) => b,
                    BodySource::SmallBuf => &s.small_buf[..usize::from(s.small_len)],
                };
                let n = src_slice.len().saturating_sub(bpos).min(dst.len());
                if n == 0 {
                    break;
                }
                dst[..n].copy_from_slice(&src_slice[bpos..bpos + n]);
                written += n;
            }
        }

        let peer_mac = s.peer_mac;
        let peer_ip = s.peer_ip;
        let peer_port = s.peer_port;
        let peer_rx_port = s.peer_rx_port;
        let seq = s.snd_una;
        let ack = s.rcv_nxt;
        let total_frame = finish_tcp_frame(
            our_mac, our_ip, peer_mac, peer_ip, peer_port, seq, ack, flags, false, written, tx_buf,
        );
        self.slots[idx].in_flight_len = written as u16;
        self.slots[idx].fin_sent = is_last;
        self.slots[idx].snd_nxt = seq
            .wrapping_add(written as u32)
            .wrapping_add(u32::from(is_last));
        let out_port = NetStack::route_tx_port(role, Some(peer_rx_port));
        send_padded(fpga, out_port, tx_buf, total_frame)
    }

    #[allow(clippy::too_many_arguments)]
    fn send_pure_ack<F: FpgaPort>(
        &mut self,
        idx: usize,
        our_mac: [u8; 6],
        our_ip: [u8; 4],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        match self.send_tcp_ctrl(idx, TCP_ACK, false, our_mac, our_ip, role, fpga, tx_buf) {
            TxSubmit::Busy => self.slots[idx].ack_pending = true,
            TxSubmit::Sent | TxSubmit::Aborted => self.slots[idx].ack_pending = false,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn send_tcp_ctrl<F: FpgaPort>(
        &self,
        idx: usize,
        flags: u8,
        with_mss: bool,
        our_mac: [u8; 6],
        our_ip: [u8; 4],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) -> TxSubmit {
        let s = &self.slots[idx];
        let total = finish_tcp_frame(
            our_mac,
            our_ip,
            s.peer_mac,
            s.peer_ip,
            s.peer_port,
            s.snd_una,
            s.rcv_nxt,
            flags,
            with_mss,
            0,
            tx_buf,
        );
        let out_port = NetStack::route_tx_port(role, Some(s.peer_rx_port));
        send_padded(fpga, out_port, tx_buf, total)
    }
}

impl Default for WebServer {
    fn default() -> Self {
        Self::new()
    }
}

#[allow(clippy::too_many_arguments)]
fn send_raw_rst<F: FpgaPort>(
    our_mac: [u8; 6],
    our_ip: [u8; 4],
    peer_mac: [u8; 6],
    peer_ip: [u8; 4],
    peer_port: u16,
    ack: u32,
    role: EffectivePortRole,
    rx_port: Port,
    fpga: &mut F,
    tx_buf: &mut [u8; MAX_FRAME],
) {
    let total = finish_tcp_frame(our_mac, our_ip, peer_mac, peer_ip, peer_port, 0, ack, TCP_RST | TCP_ACK, false, 0, tx_buf);
    let out_port = NetStack::route_tx_port(role, Some(rx_port));
    let _ = send_padded(fpga, out_port, tx_buf, total);
}

#[allow(clippy::too_many_arguments)]
fn finish_tcp_frame(
    our_mac: [u8; 6],
    our_ip: [u8; 4],
    peer_mac: [u8; 6],
    peer_ip: [u8; 4],
    peer_port: u16,
    seq: u32,
    ack: u32,
    flags: u8,
    with_mss: bool,
    payload_len: usize,
    buf: &mut [u8; MAX_FRAME],
) -> usize {
    let tcp_hdr_len = if with_mss { 24 } else { 20 };
    let tcp_len = tcp_hdr_len + payload_len;
    let ip_len = 20 + tcp_len;
    let total = 14 + ip_len;

    buf[0..6].copy_from_slice(&peer_mac);
    buf[6..12].copy_from_slice(&our_mac);
    buf[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());

    buf[14..34].fill(0);
    buf[14] = 0x45;
    buf[16..18].copy_from_slice(&(ip_len as u16).to_be_bytes());
    buf[22] = 64;
    buf[23] = 6; // TCP
    buf[26..30].copy_from_slice(&our_ip);
    buf[30..34].copy_from_slice(&peer_ip);
    let ip_csum = ipv4_header_checksum(&buf[14..34]);
    buf[24..26].copy_from_slice(&ip_csum.to_be_bytes());

    let t = &mut buf[34..34 + tcp_hdr_len];
    t.fill(0);
    t[0..2].copy_from_slice(&80u16.to_be_bytes());
    t[2..4].copy_from_slice(&peer_port.to_be_bytes());
    t[4..8].copy_from_slice(&seq.to_be_bytes());
    t[8..12].copy_from_slice(&ack.to_be_bytes());
    t[12] = ((tcp_hdr_len / 4) as u8) << 4;
    t[13] = flags;
    t[14..16].copy_from_slice(&(REQ_BUF_LEN as u16).to_be_bytes());
    if with_mss {
        t[20] = 2; // MSS option
        t[21] = 4;
        t[22..24].copy_from_slice(&(TCP_MSS as u16).to_be_bytes());
    }

    let csum = tcp_checksum(our_ip, peer_ip, &buf[34..34 + tcp_len]);
    buf[34 + 16..34 + 18].copy_from_slice(&csum.to_be_bytes());
    total
}

fn tcp_checksum(src_ip: [u8; 4], dst_ip: [u8; 4], tcp_seg: &[u8]) -> u16 {
    let mut sum = 0u32;
    sum += u32::from(u16::from_be_bytes([src_ip[0], src_ip[1]]));
    sum += u32::from(u16::from_be_bytes([src_ip[2], src_ip[3]]));
    sum += u32::from(u16::from_be_bytes([dst_ip[0], dst_ip[1]]));
    sum += u32::from(u16::from_be_bytes([dst_ip[2], dst_ip[3]]));
    sum += 6u32;
    sum += tcp_seg.len() as u32;
    let mut i = 0;
    while i + 1 < tcp_seg.len() {
        sum += u32::from(u16::from_be_bytes([tcp_seg[i], tcp_seg[i + 1]]));
        i += 2;
    }
    if i < tcp_seg.len() {
        sum += u32::from(tcp_seg[i]) << 8;
    }
    while (sum >> 16) != 0 {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    !(sum as u16)
}

fn build_http_header(
    out: &mut [u8; 160],
    status: &str,
    content_type: &str,
    encoding: Option<&str>,
    content_len: usize,
) -> usize {
    let mut w = JsonBuf::new(out);
    w.str("HTTP/1.1 ");
    w.str(status);
    w.str("\r\nContent-Type: ");
    w.str(content_type);
    if let Some(enc) = encoding {
        w.str("\r\nContent-Encoding: ");
        w.str(enc);
    }
    w.str("\r\nContent-Length: ");
    w.u32(content_len as u32);
    w.str("\r\nConnection: close\r\n\r\n");
    w.pos
}

/// Render `/api/state` JSON cleanly inside the shared 1,024 B buffer.
pub fn render_state_json(s: &WebSnapshot, out: &mut [u8; STATE_BUF_LEN]) -> usize {
    let mut w = JsonBuf::new(out);
    w.str("{\"primary\":\"");
    w.str(s.cfg.primary_proto.as_str());
    w.str("\",\"clock\":\"");
    w.str(s.cfg.clock_mode.as_str());
    w.str("\",\"policy\":\"");
    w.str(s.cfg.port_policy.as_str());
    w.str("\",\"role\":\"");
    w.str(s.role.as_str());
    w.str("\",\"links\":[");
    w.u32(u32::from(s.links.a_up));
    w.str(",");
    w.u32(u32::from(s.links.b_up));
    w.str("],\"ip_mode\":");
    w.u32(s.cfg.ip_cfg.mode as u32);
    w.str(",\"ip\":\"");
    w.ip(s.ip);
    w.str("\",\"mask\":\"");
    w.ip(s.mask);
    w.str("\",\"gw\":\"");
    w.ip(s.gw);
    w.str("\",\"mute\":\"");
    w.str(match s.mute {
        MuteState::Running => "run",
        MuteState::Muted => "mute",
        MuteState::MutedNoClock => "noclk",
    });
    w.str("\",\"pll\":");
    w.bool(s.pll_locked);
    w.str(",\"ptp\":\"");
    w.str(s.ptp_role.as_str());
    w.str("\",\"a50_ok\":");
    w.bool(s.aes50_ok);
    w.str(",\"a50dev\":\"");
    w.byte(s.cfg.aes50_device_char);
    w.str("\",\"a50m\":");
    w.bool(s.cfg.aes50_master);
    w.str(",\"saved\":");
    w.bool(s.saved);
    w.str(",\"save_ok\":");
    w.bool(s.save_ok);
    w.str(",\"cfg_seq\":");
    w.u32(s.cfg_seq);
    w.str(",\"preamp_rw\":");
    w.bool(s.cfg.primary_proto == PrimaryProto::Aes67);
    w.str(",\"tx_en\":");
    w.u32(u32::from(s.cfg.aes67_tx_cfg.enable_mask));
    w.str(",\"tx_pm\":");
    w.u32(u32::from(s.cfg.aes67_tx_cfg.port_mask));
    w.str(",\"tx_mc\":\"");
    w.ip(s.cfg.aes67_tx_cfg.base_mcast);
    w.str("\",\"a67\":[");
    w.u32(s.aes67_counts.0);
    w.str(",");
    w.u32(s.aes67_counts.1);
    w.str(",");
    w.u32(s.aes67_counts.2);
    w.str("],\"phantom\":");
    w.u32(s.phantom);
    w.str(",\"gains\":[");
    for (i, &g) in s.gains.iter().enumerate() {
        if i > 0 {
            w.str(",");
        }
        w.i32(i32::from(g));
    }
    w.str("]}");
    w.pos
}

/// Parse partial or full JSON config patch over `base` and run full `DeviceConfig::validate`.
pub fn parse_config_patch(body: &[u8], mut cfg: DeviceConfig) -> Result<DeviceConfig, ()> {
    if let Some(s) = json_get_str(body, b"primary") {
        cfg.primary_proto = match s {
            b"sg" => PrimaryProto::SoundGrid,
            b"aes67" => PrimaryProto::Aes67,
            b"aes50" => PrimaryProto::Aes50,
            _ => return Err(()),
        };
    }
    if let Some(s) = json_get_str(body, b"clock") {
        cfg.clock_mode = match s {
            b"auto" => ClockMode::Auto,
            b"internal" => ClockMode::Internal,
            _ => return Err(()),
        };
    }
    if let Some(s) = json_get_str(body, b"policy") {
        cfg.port_policy = match s {
            b"auto" => PortPolicy::AutoSafe,
            b"single_a" => PortPolicy::SingleA,
            b"single_b" => PortPolicy::SingleB,
            b"standby" => PortPolicy::ActiveStandby,
            b"lacp" => PortPolicy::Lacp,
            b"static_lag" => PortPolicy::StaticLag,
            b"switch" => PortPolicy::DaisyChainSwitch,
            b"aes50_a" => PortPolicy::Aes50OnA,
            b"aes50_b" => PortPolicy::Aes50OnB,
            _ => return Err(()),
        };
    }
    if let Some(s) = json_get_str(body, b"a50dev") {
        if s.len() != 1 {
            return Err(());
        }
        cfg.aes50_device_char = s[0];
    }
    if let Some(b) = json_get_bool(body, b"a50m") {
        cfg.aes50_master = b;
    }
    if let Some(v) = json_get_u32(body, b"ip_mode") {
        cfg.ip_cfg.mode = IpMode::from_u8(v as u8).ok_or(())?;
    }
    if let Some(s) = json_get_str(body, b"ip") {
        cfg.ip_cfg.ip = parse_ipv4(s).ok_or(())?;
    }
    if let Some(s) = json_get_str(body, b"mask") {
        cfg.ip_cfg.mask = parse_ipv4(s).ok_or(())?;
    }
    if let Some(s) = json_get_str(body, b"gw") {
        cfg.ip_cfg.gw = parse_ipv4(s).ok_or(())?;
    }
    if let Some(v) = json_get_u32(body, b"tx_en") {
        if v > 15 {
            return Err(());
        }
        cfg.aes67_tx_cfg.enable_mask = v as u8;
    }
    if let Some(v) = json_get_u32(body, b"tx_pm") {
        if v > 15 {
            return Err(());
        }
        cfg.aes67_tx_cfg.port_mask = v as u8;
    }
    if let Some(v) = json_get_u32(body, b"tx_pt") {
        cfg.aes67_tx_cfg.pt = v.min(255) as u8;
    }
    if let Some(v) = json_get_u32(body, b"tx_udp") {
        cfg.aes67_tx_cfg.udp_port = v.min(65535) as u16;
    }
    if let Some(s) = json_get_str(body, b"tx_mc") {
        cfg.aes67_tx_cfg.base_mcast = parse_ipv4(s).ok_or(())?;
    }
    cfg.validate().map_err(|_| ())?;
    Ok(cfg)
}

struct JsonBuf<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> JsonBuf<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    fn byte(&mut self, b: u8) {
        if self.pos < self.buf.len() {
            self.buf[self.pos] = b;
            self.pos += 1;
        }
    }

    fn str(&mut self, s: &str) {
        let bytes = s.as_bytes();
        let n = bytes.len().min(self.buf.len().saturating_sub(self.pos));
        self.buf[self.pos..self.pos + n].copy_from_slice(&bytes[..n]);
        self.pos += n;
    }

    fn bool(&mut self, v: bool) {
        self.str(if v { "true" } else { "false" });
    }

    fn u32(&mut self, mut v: u32) {
        let mut tmp = [0u8; 10];
        let mut n = 0;
        loop {
            tmp[n] = b'0' + (v % 10) as u8;
            n += 1;
            v /= 10;
            if v == 0 {
                break;
            }
        }
        while n > 0 {
            n -= 1;
            self.byte(tmp[n]);
        }
    }

    fn i32(&mut self, v: i32) {
        if v < 0 {
            self.byte(b'-');
            self.u32(v.unsigned_abs());
        } else {
            self.u32(v as u32);
        }
    }

    fn ip(&mut self, ip: [u8; 4]) {
        for (i, &b) in ip.iter().enumerate() {
            if i > 0 {
                self.byte(b'.');
            }
            self.u32(u32::from(b));
        }
    }
}

fn find_bytes(hay: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() || needle.len() > hay.len() {
        return None;
    }
    hay.windows(needle.len()).position(|w| w == needle)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContentLength {
    Missing,
    Valid(usize),
    Malformed,
    Overflow,
}

pub fn parse_content_length(hdr: &[u8]) -> ContentLength {
    let mut found: Option<usize> = None;
    let mut i = 0;
    while i < hdr.len() {
        let line_end = find_bytes(&hdr[i..], b"\r\n").map(|o| i + o).unwrap_or(hdr.len());
        let line = &hdr[i..line_end];
        if line.len() >= 15 && eq_ignore_ascii_case(&line[..15], b"content-length:") {
            let mut p = 15;
            while p < line.len() && matches!(line[p], b' ' | b'\t') {
                p += 1;
            }
            let mut end = line.len();
            while end > p && matches!(line[end - 1], b' ' | b'\t') {
                end -= 1;
            }
            let digits = &line[p..end];
            if digits.is_empty() {
                return ContentLength::Malformed;
            }
            let mut val: Option<usize> = Some(0);
            for &b in digits {
                if !b.is_ascii_digit() {
                    return ContentLength::Malformed;
                }
                if let Some(cur) = val {
                    val = cur
                        .checked_mul(10)
                        .and_then(|v| v.checked_add(usize::from(b - b'0')));
                }
            }
            let Some(parsed) = val else {
                return ContentLength::Overflow;
            };
            if let Some(prev) = found {
                if prev != parsed {
                    return ContentLength::Malformed;
                }
            }
            found = Some(parsed);
        }
        i = line_end.saturating_add(2);
    }
    match found {
        Some(v) => ContentLength::Valid(v),
        None => ContentLength::Missing,
    }
}

fn eq_ignore_ascii_case(a: &[u8], b: &[u8]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(&x, &y)| x.to_ascii_lowercase() == y.to_ascii_lowercase())
}

fn json_find_val<'a>(body: &'a [u8], key: &[u8]) -> Option<&'a [u8]> {
    let mut i = 0;
    while i + key.len() + 3 < body.len() {
        if body[i] == b'"' && &body[i + 1..i + 1 + key.len()] == key && body[i + 1 + key.len()] == b'"' {
            let mut p = i + 2 + key.len();
            while p < body.len() && matches!(body[p], b' ' | b'\t' | b'\r' | b'\n') {
                p += 1;
            }
            if p < body.len() && body[p] == b':' {
                p += 1;
                while p < body.len() && matches!(body[p], b' ' | b'\t' | b'\r' | b'\n') {
                    p += 1;
                }
                return Some(&body[p..]);
            }
        }
        i += 1;
    }
    None
}

fn json_get_str<'a>(body: &'a [u8], key: &[u8]) -> Option<&'a [u8]> {
    let v = json_find_val(body, key)?;
    if v.first().copied() != Some(b'"') {
        return None;
    }
    let rest = &v[1..];
    let end = rest.iter().position(|&b| b == b'"')?;
    Some(&rest[..end])
}

fn json_get_i32(body: &[u8], key: &[u8]) -> Option<i32> {
    let v = json_find_val(body, key)?;
    let (neg, mut p) = if v.first().copied() == Some(b'-') {
        (true, 1usize)
    } else {
        (false, 0usize)
    };
    let start = p;
    let mut acc = 0i32;
    while p < v.len() && v[p].is_ascii_digit() {
        acc = acc.checked_mul(10)?.checked_add(i32::from(v[p] - b'0'))?;
        p += 1;
    }
    if p == start {
        return None;
    }
    Some(if neg { -acc } else { acc })
}

fn json_get_u32(body: &[u8], key: &[u8]) -> Option<u32> {
    let v = json_find_val(body, key)?;
    let mut p = 0;
    let mut acc = 0u32;
    while p < v.len() && v[p].is_ascii_digit() {
        acc = acc.checked_mul(10)?.checked_add(u32::from(v[p] - b'0'))?;
        p += 1;
    }
    (p > 0).then_some(acc)
}

fn json_get_bool(body: &[u8], key: &[u8]) -> Option<bool> {
    let v = json_find_val(body, key)?;
    if v.starts_with(b"true") || v.starts_with(b"1") {
        Some(true)
    } else if v.starts_with(b"false") || v.starts_with(b"0") {
        Some(false)
    } else {
        None
    }
}

pub fn parse_ipv4(s: &[u8]) -> Option<[u8; 4]> {
    let mut out = [0u8; 4];
    let mut oct = 0usize;
    let mut val = 0u16;
    let mut digits = 0u8;
    for &b in s {
        if b == b'.' {
            if digits == 0 || oct >= 3 || val > 255 {
                return None;
            }
            out[oct] = val as u8;
            oct += 1;
            val = 0;
            digits = 0;
        } else if b.is_ascii_digit() {
            val = val * 10 + u16::from(b - b'0');
            digits += 1;
            if digits > 3 || val > 255 {
                return None;
            }
        } else {
            return None;
        }
    }
    if oct != 3 || digits == 0 || val > 255 {
        return None;
    }
    out[3] = val as u8;
    Some(out)
}
