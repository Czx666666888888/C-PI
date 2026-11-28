from pathlib import Path
import sys,json,struct,re
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(Path(__file__).parent/'test_deps'))
from elftools.elf.elffile import ELFFile
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_PC,UC_ARM_REG_R0,UC_ARM_REG_PRIMASK
P=R/'build/tests/ops9_tests.axf'
u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
u.mem_map(0x08000000,0x10000);u.mem_map(0x20000000,0x10000)
u.mem_map(0x40000000,0x30000);u.mem_map(0xe000e000,0x2000)
with P.open('rb') as f:
    elf=ELFFile(f);symbols={}
    for s in elf.iter_segments():
        if s['p_type']=='PT_LOAD':
            addr=s['p_vaddr'];size=s['p_memsz'];data=s.data()
            if data:u.mem_write(addr,data)
            if size>len(data):u.mem_write(addr+len(data),bytes(size-len(data)))
    for section in elf.iter_sections():
        if section['sh_type']=='SHT_SYMTAB':
            for sym in section.iter_symbols():symbols[sym.name]=sym['st_value']
stop=0x0800fff0
u.mem_write(stop,b'\x00\xbe')
u.reg_write(UC_ARM_REG_SP,0x2000fff0);u.reg_write(UC_ARM_REG_LR,stop|1);u.reg_write(UC_ARM_REG_PRIMASK,0)
u.hook_add(UC_HOOK_CODE,lambda uc,a,size,user:uc.emu_stop(),begin=stop,end=stop)
u.emu_start(symbols['core_run_tests']|1,stop+2,count=10000000)
assert u.reg_read(UC_ARM_REG_PC)==stop,'test did not return'
def word(name):return struct.unpack('<I',u.mem_read(symbols[name],4))[0]
result={k:word(k) for k in ['tests_total','tests_failed','tests_fail_mask']}
result['method']='Real ARMCC5 Cortex-M3 ELF executed with Unicorn; actual C core and EXTI ISRs, synthetic MMIO, no physical hardware.'
out=P.parent/'arm_test_results.json';out.write_text(json.dumps(result,indent=2),encoding='utf-8')
print(result)
assert result['tests_failed']==0,result
