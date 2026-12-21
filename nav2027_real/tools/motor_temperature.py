"""Read live sentry motor feedback with a local CMSIS-DAP, without halting the MCU."""
from pathlib import Path
import struct
import subprocess
import tempfile


ELF = Path(__file__).resolve().parents[2] / 'c-board/build-sentinel/output/app.elf'
MOTORS = {
    'fl': ('左前轮', 'M3508'), 'fr': ('右前轮', 'M3508'),
    'bl': ('左后轮', 'M3508'), 'br': ('右后轮', 'M3508'),
    'yaw': ('云台偏航', 'GM6020'), 'pitch': ('云台俯仰', 'GM6020'),
    'friction_l': ('左摩擦轮', 'M3508'), 'friction_r': ('右摩擦轮', 'M3508'),
    'loader': ('拨弹', 'M2006'),
}


def layout(elf):
    """Offline ELF lookup only. GDB never connects to the target."""
    expr = {name: f'&motor_{name}' for name in MOTORS}
    expr.update(tick='&uwTick', pool='&dji_motor_storage', size='sizeof(dji_motor_storage)',
                stride='sizeof(DJIMotorInstance)', daemons='&daemon_instances',
                dsize='sizeof(daemon_instances)', dstride='sizeof(DaemonInstance)')
    for name, (_, kind) in MOTORS.items():
        expr[kind] = kind
    for name, field in [('temp', 'measure.temperature'), ('kind', 'motor_type'),
                        ('init', 'feedback_initialized'), ('daemon', 'daemon')]:
        expr[name] = f'&((DJIMotorInstance*)0)->{field}'
    for name in ('timeout_ms', 'deadline_ms', 'has_feed', 'offline_notified', 'owner'):
        expr[name] = f'&((DaemonInstance*)0)->{name}'
    args = ['gdb-multiarch', '-q', '-nx', '-batch', '-iex', 'set auto-load off', str(elf)]
    for key, value in expr.items():
        args += ['-ex', f'printf "{key} %u\\n", {value}']
    result = subprocess.run(args, timeout=5, capture_output=True, text=True, check=True)
    values = {k: int(v) for k, v in (s.split() for s in result.stdout.splitlines())}
    if values.keys() != expr.keys():
        raise ValueError('ELF 缺少电机调试符号')
    return values


def reader_script(elf):
    v = layout(elf)
    # Check the vector table and code/data samples before following any pointers.
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / 'app.bin'
        subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', str(elf), str(binary)],
                       timeout=5, capture_output=True, check=True)
        image = binary.read_bytes()
    words = []
    for offset in (0, len(image) // 8 * 4, (len(image) - 8) & ~3):
        for n, value in enumerate(struct.unpack_from('<II', image, offset)):
            address = 0x08000000 + offset + 4*n
            words.append(f'if {{[read_memory {address} 32 1] != {value}}} {{error "ELF_MISMATCH"}}')
    motors = ' '.join(f'{name} {v[name]} {v[kind]}' for name, (_, kind) in MOTORS.items())
    for key in ('timeout_ms', 'deadline_ms', 'has_feed', 'offline_notified', 'owner'):
        if v[key] % 4 or v[key] >= v['dstride']:
            raise ValueError('无法解析电机在线状态')
        v[key] //= 4
    v['daemon_words'] = v['dstride'] // 4
    # mem_ap avoids the cortex_m target's debug-register writes. Never enable
    # a debug server, run a reset handler, or leave the USB probe claimed.
    return """
transport select swd
adapter speed 2000
gdb_port disabled
telnet_port disabled
tcl_port disabled
swd newdap chip cpu -expected-id 0x2ba01477
dap create chip.dap -chain-position chip.cpu
target create chip.mem mem_ap -dap chip.dap -ap-num 0
init
%(checks)s
set before [read_memory %(tick)d 32 1]
foreach {name ptr expected} {%(motors)s} {
    set m [read_memory $ptr 32 1]
    if {$m < %(pool)d || $m >= %(pool)d + %(size)d || ($m - %(pool)d) %% %(stride)d} {continue}
    if {[read_memory [expr {$m + %(kind)d}] 8 1] != $expected} {continue}
    if {![read_memory [expr {$m + %(init)d}] 8 1]} {continue}
    set d [read_memory [expr {$m + %(daemon)d}] 32 1]
    if {$d < %(daemons)d || $d >= %(daemons)d + %(dsize)d || ($d - %(daemons)d) %% %(dstride)d} {continue}
    # A delayed USB transaction can take longer than the 20 ms CAN timeout.
    # Read the daemon in one burst and require a new feed during this sample.
    set state [read_memory $d 32 %(daemon_words)d]
    if {[lindex $state %(owner)d] != $m || ![lindex $state %(has_feed)d]} {continue}
    if {[lindex $state %(offline_notified)d]} {continue}
    set expiry [lindex $state %(deadline_ms)d]
    set fed [expr {($expiry - [lindex $state %(timeout_ms)d]) & 0xffffffff}]
    set temp [read_memory [expr {$m + %(temp)d}] 8 1]
    set elapsed [expr {([read_memory %(tick)d 32 1] - $before) & 0xffffffff}]
    if {$elapsed < 3000 && (($fed - $before) & 0xffffffff) <= $elapsed} {echo "MOTOR $name $temp"}
}
if {[read_memory %(tick)d 32 1] == $before} {error "TICK_STOPPED"}
echo "SAMPLE_DONE"
shutdown
""" % dict(v, checks='\n'.join(words), motors=motors)


def sample(script):
    result = subprocess.run(['openocd', '-f', 'interface/cmsis-dap.cfg', '-c', script],
                            timeout=3, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    lines = result.stdout.splitlines()
    if result.returncode or 'SAMPLE_DONE' not in lines:
        reason = '固件与 ELF 不匹配' if 'ELF_MISMATCH' in result.stdout else (
            'C 板时钟停止' if 'TICK_STOPPED' in result.stdout else 'DAP 或 C 板不可用')
        raise OSError(reason)
    readings = {}
    for line in lines:
        if line.startswith('MOTOR '):
            _, name, temp = line.split()
            # C610 returns Null at DATA[6]. It cannot measure M2006 temperature.
            readings[name] = None if name == 'loader' else int(temp, 0)
    return readings
