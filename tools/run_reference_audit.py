"""Build mathematical differential checks using the pinned upstream files."""
from pathlib import Path
import subprocess
import json
import hashlib

ROOT = Path(__file__).resolve().parents[1]
REF = ROOT / 'audit/reference/simplefoc_v2_2_1'
OUT = ROOT / 'build/reference-audit'

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    source=(REF/'BLDCMotor.cpp').read_text(encoding='utf-8-sig')
    start=source.index('void BLDCMotor::setPhaseVoltage(')
    opening=source.index('{',start)
    depth=1
    end=opening+1
    while depth:
        if source[end]=='{': depth+=1
        elif source[end]=='}': depth-=1
        end+=1
    (OUT/'generated_reference_modulation.inc').write_text(source[start:end],encoding='utf-8')
    commands=[
      ['gcc','-std=c11','-O2','-ICore/Inc','-c','Core/Src/foc_math.c','-o',str(OUT/'foc_math.o')],
      ['g++','-std=c++11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-variable',
       '-Iaudit/ref_stubs','-ICore/Inc','-I'+str(OUT),'audit/test_reference_equivalence.cpp',
       str(REF/'CurrentSense.cpp'),str(REF/'pid.cpp'),str(REF/'lowpass_filter.cpp'),str(OUT/'foc_math.o'),
       '-o',str(OUT/'reference_equivalence.exe')],
      [str(OUT/'reference_equivalence.exe')]
    ]
    log=[]
    for cmd in commands:
        result=subprocess.run(cmd,cwd=ROOT,capture_output=True,text=True)
        log.append({'command':cmd,'exit_code':result.returncode,'stdout':result.stdout,'stderr':result.stderr})
        print(result.stdout,end='')
        if result.returncode:
            print(result.stderr)
            (OUT/'results.json').write_text(json.dumps(log,indent=2)+'\n',encoding='utf-8')
            return result.returncode
    (OUT/'results.json').write_text(json.dumps(log,indent=2)+'\n',encoding='utf-8')
    manifest={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in REF.iterdir() if p.is_file()}
    (ROOT/'audit/reference_manifest.json').write_text(json.dumps({'tag':'v2.2.1','source':'https://github.com/simplefoc/Arduino-FOC/tree/v2.2.1','sha256':manifest},indent=2)+'\n',encoding='utf-8')
    return 0

if __name__=='__main__':
    raise SystemExit(main())
