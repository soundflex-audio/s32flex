"""Run from fpga/ with Python, Icarus Verilog and vvp."""
from pathlib import Path
import subprocess as sp
cases = {
    'migration': '+a=1514',
    'in-place': '+a=1514 +move=0',
    'control-both': '+a=1000 +b=1000',
    'sequence-wrap': '+a=1514 +wrap=1',
    'priority': '+width=1 +mixed=1 +from=504 +to=515',
    'fpp16': '+mode=1 +width=10 +from=496 +to=515 +move=0',
    'fpp16-wrap': '+mode=1 +width=10 +from=496 +to=515 +move=0 +wrap=1',
    'fpp32': '+mode=2 +width=11 +wrap=1',
    'immediate': '+width=2 +cut=505 +from=504 +to=507',
    'limit': '+width=1 +move=0 +from=504 +to=521 +loss=1',
}
Path('build').mkdir(exist_ok=True)
def build(name):
    out = 'build/'+name+'.vvp'
    sp.run(['iverilog','-g2012','-Irtl','-s',name,'-o',out,'tb/'+name+'.sv','rtl/tx.sv'],check=True)
    return out
def run(out, args=''):
    r = sp.run(['vvp',out,*args.split()],capture_output=True,text=True,timeout=30)
    if r.returncode or 'PASS' not in r.stdout:
        print(r.stdout,r.stderr)
        raise SystemExit(1)
    print(next(x for x in r.stdout.splitlines() if 'PASS' in x))
if __name__=='__main__':
    pair=build('tb_tx_migrate')
    run(pair)
    run(pair,'+both')
    out=build('tb_tx_backlog')
    for label,args in cases.items():
        print(label,end=' ',flush=True)
        run(out,args)

    for step in range(496,512):
        print('control request at',step,end=' ',flush=True)
        run(out,f'+a=1514 +inject={step}')
