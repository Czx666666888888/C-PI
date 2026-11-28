"""Run actual firmware ELF with synthetic STM32 MMIO/UART/interrupt events.
This checks software behaviour and pin modes, not electrical characteristics.
"""
from pathlib import Path
import sys,struct,json
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(Path(__file__).parent/'test_deps'))
from elftools.elf.elffile import ELFFile
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_CODE,UC_HOOK_MEM_READ,UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_PC
reports=[]
for mode in ['debug','product']:
    u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
    for addr,size in [(0x08000000,0x10000),(0x20000000,0x10000),(0x40000000,0x30000),(0xe000e000,0x2000),(0xe0042000,0x1000)]:u.mem_map(addr,size)
    sy={};tx=[];stop=0x0800fff0
    p=R/f'build/{mode}/ops9_{mode}.axf'
    with p.open('rb') as f:
        e=ELFFile(f)
        for seg in e.iter_segments():
            if seg['p_type']=='PT_LOAD':
                data=seg.data();u.mem_write(seg['p_vaddr'],data+bytes(seg['p_memsz']-len(data)))
        for section in e.iter_sections():
            if section['sh_type']=='SHT_SYMTAB':
                for s in section.iter_symbols():sy[s.name]=s['st_value']
    def w(addr,v):u.mem_write(addr,struct.pack('<I',v&0xffffffff))
    def r(addr):return struct.unpack('<I',u.mem_read(addr,4))[0]
    def ready(uc,access,addr,size,value,user):
        if addr==0x40021000:w(addr,r(addr)|0x02020002)
        elif addr==0x40021004 and r(addr)&3==2:w(addr,(r(addr)&~12)|8)
    def written(uc,access,addr,size,value,user):
        if addr==0x40004404:tx.append(value&255)
        for base in [0x40010800,0x40010c00]:
            if addr==base+0x10:w(base+0x0c,(r(base+0x0c)|(value&65535))&~(value>>16))
            elif addr==base+0x14:w(base+0x0c,r(base+0x0c)&~value)
    u.hook_add(UC_HOOK_MEM_READ,ready,begin=0x40021000,end=0x40021004)
    u.hook_add(UC_HOOK_MEM_WRITE,written,begin=0x40004404,end=0x40004404)
    u.hook_add(UC_HOOK_MEM_WRITE,written,begin=0x40010810,end=0x40010c14)
    u.mem_write(stop,b'\x00\xbe');u.hook_add(UC_HOOK_CODE,lambda uc,a,s,user:uc.emu_stop(),begin=stop,end=stop)
    u.reg_write(UC_ARM_REG_SP,r(0x08000000));u.reg_write(UC_ARM_REG_LR,stop|1)
    def call(name):
        context=u.context_save();u.reg_write(UC_ARM_REG_LR,stop|1)
        u.emu_start(sy[name]|1,stop+2,count=100000)
        assert u.reg_read(UC_ARM_REG_PC)==stop,name
        u.context_restore(context)
    def run():u.emu_start(u.reg_read(UC_ARM_REG_PC)|1,stop+2,count=3000)
    def drain():
        w(0x40004400,0x80)
        for _ in range(1200):
            if not r(0x4000440c)&0x80:break
            call('USART2_IRQHandler')
        else:raise AssertionError('TX did not drain')
    def imu_frame():
        frame=bytes([0x55,0x53]+[0]*8+[0xa8])
        for b in frame:
            w(0x40013800,0x20);w(0x40013804,b);call('USART1_IRQHandler')
        w(0x40013800,0x80)
    # Start at the real reset handler: ARM microlib performs scatter-load
    # initialisation (including nonzero .data) before calling main.
    u.emu_start(sy['Reset_Handler']|1,stop+2,count=20000)
    # Actual platform_init register writes: both INDEX GPIO nibbles input floating.
    assert r(0x40010c04)>>24==0x44,'PB14/15 not inputs'
    assert r(0xe0042004)&0xd00==(0xd00 if mode=='debug' else 0),'debug halt freeze configuration'
    assert r(0x40010804)&15==4 and (r(0x40010800)&15)==4,'STEP pins not inputs'
    assert (r(0x40010804)>>8)&255==0x44,'DIR pins not inputs'
    assert (r(0x40010800)>>16)&255==0 and (r(0x40010c00)&15)==0,'test outputs not high-Z'
    assert r(0x40010004)&4,'USART1 not remapped'
    assert r(0x40012c08)&255==0x57 and r(0x40000008)&255==0x57,'timer input clock configuration'
    drain();boot=bytes(tx);tx.clear()
    assert (b'OPS9 SDI DEBUG' in boot) if mode=='debug' else (not boot),(mode,boot[:300],len(boot),hex(u.reg_read(UC_ARM_REG_PC)),r(sy['text_mode']),r(sy['th2']),r(sy['tt2']))
    for ms in range(1,341):
        w(sy['ops_ms'],ms)
        if ms in [1,11,21]:imu_frame()
        if ms==15:
            # 100 forward +100 reverse in a SINGLE update interval, actual IRQ code.
            for high in [True,False]:
                w(0x40010808,(1<<10) if high else 0)
                for _ in range(100):
                    w(0x40010414,1<<8);call('EXTI9_5_IRQHandler')
                    w(0x40012c24,(r(0x40012c24)+1)&65535)
        run();drain()
        if ms==30:
            if mode=='product':
                assert len(tx)>=14 and len(tx)%14==0,bytes(tx)
                assert all(tx[i]==0x5c for i in range(0,len(tx),14))
                # Net reversal must not create position displacement.
                for i in range(0,len(tx),14):assert all(abs(v)<1e-5 for v in struct.unpack('<fff',bytes(tx[i+1:i+13])))
        if ms==325:before=len(tx)
    assert not r(sy['valid']),'IMU timeout did not invalidate pose'
    if mode=='product':assert len(tx)==before,'product kept transmitting stale pose'
    else:
        assert b'RAW=200 HW=200' in bytes(tx),'counter diagnostic missing'
        assert b'POS_mm=0.00,0.00' in bytes(tx),'floating point text output not rendered'
    # Exercise the entire diagnostic command/state machine with synthetic wires
    # from PA4/PA5/PB0 through two ideal inverters back to each MCU input.
    loopbacks=[]
    if mode=='debug':
        sim_ms=341
        for axis in [0,1]:
            tx.clear()
            for b in ('!TEST '+('Y' if axis else 'X')+'\n').encode():
                w(0x40004400,0x20);w(0x40004404,b);call('USART2_IRQHandler')
            w(0x40004400,0x80)
            previous=0
            for ms in range(sim_ms,sim_ms+1700):
                w(sy['ops_ms'],ms);run()
                bits=((r(0x4001080c)>>4)&3)|((r(0x40010c0c)&1)<<2)
                smask=1 if axis else 1<<8;dmask=1<<(11 if axis else 10);imask=1<<(15 if axis else 14)
                w(0x40010808,(r(0x40010808)&~(smask|dmask))|(smask if bits&1 else 0)|(dmask if bits&2 else 0))
                w(0x40010c08,(r(0x40010c08)&~imask)|(imask if bits&4 else 0))
                if bits&1 and not previous&1:
                    tim=0x40000000 if axis else 0x40012c00
                    w(tim+0x24,(r(tim+0x24)+1)&65535);w(0x40010414,smask);call('EXTI0_IRQHandler' if axis else 'EXTI9_5_IRQHandler')
                flags=(imask if bits&4 and not previous&4 else 0)|((1<<(11 if axis else 10)) if (bits^previous)&2 else 0)
                if flags:w(0x40010414,flags);call('EXTI15_10_IRQHandler')
                previous=bits;drain()
            expected=('TEST '+('Y' if axis else 'X')+' END static_fail=0 RAW=200 HW=200 net=0 INDEX=1 PASS').encode()
            assert expected in bytes(tx),bytes(tx)[-2000:]
            loopbacks.append('Y' if axis else 'X');sim_ms+=1700
    reports.append(dict(target=mode,index_input=True,test_outputs_high_z=True,timer_ti1=True,
        boot_ascii=(mode=='debug'),within_interval_reversal_zero=True,imu_timeout_invalid=True,
        no_binary_on_stale_pose=True if mode=='product' else None,
        ideal_loopback_test_commands_passed=loopbacks,captured_tx_bytes=len(tx)))
out=R/'build/firmware_smoke_results.json'
out.write_text(json.dumps(reports,indent=2),encoding='utf-8');print(reports)
