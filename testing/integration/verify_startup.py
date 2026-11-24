"""Run startup fault injection with an installed C compiler (no hardware)."""
from pathlib import Path
import argparse,subprocess,json,tempfile
p=argparse.ArgumentParser()
p.add_argument('--cc',default='gcc')
p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
root=Path(__file__).resolve().parents[2]
app=root/'app_program'
here=Path(__file__).resolve().parent
a.output.mkdir(parents=True,exist_ok=True)
sources=[here/'test_startup.c',app/'app_main.c',app/'app_runtime.c',app/'mission_lifecycle.c',app/'mission_fsm.c',*[app/f'subsystem{n}/subsystem{n}.c' for n in range(1,6)]]
includes=[here/'stubs',app,*[app/f'subsystem{n}' for n in range(1,6)]]
cases=[('normal',0,0),*[('hardware',n,0) for n in range(1,6)],*[('queue',n,0) for n in range(1,4)],*[('create',n,0) for n in range(1,8)],*[('start',n,0) for n in range(1,8)],*[('normal',0,n) for n in range(1,4)]]
records=[]
for profile in [0,1]:
    exe=a.output/f'startup-test{profile}.exe'
    # No sanitizer runtime is assumed. Firmware sources use the test kernel only here.
    command=[a.cc,'-std=c11','-Wall','-Wextra','-Werror','-DCAR_HOST_TEST',f'-DAPP_TEST={profile}',*[f'-I{x}' for x in includes],*map(str,sources),'-o',str(exe)]
    result=subprocess.run(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    (a.output/f'compile-test{profile}.log').write_text(json.dumps(command)+'\n'+result.stdout)
    if result.returncode:raise SystemExit(result.stdout)
    for case in (cases if profile==0 else [('normal',0,0)]):
        result=subprocess.run([str(exe),*map(str,case)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        print(result.stdout,end='')
        records.append({'profile':profile,'case':case,'exit':result.returncode,'output':result.stdout})
        if result.returncode:raise SystemExit(1)
(a.output/'results.json').write_text(json.dumps(records,indent=2)+'\n')
print(f'{len(records)} startup scenarios passed')
