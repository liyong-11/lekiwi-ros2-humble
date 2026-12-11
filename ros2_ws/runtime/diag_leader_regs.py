from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)
bus = leader.bus
names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']

# 先探测 bus 支持哪些寄存器
print('=== bus 支持的寄存器（部分） ===')
try:
    regs = list(bus._definitions.keys()) if hasattr(bus, '_definitions') else []
    interesting = [r for r in regs if any(k in r.lower() for k in
        ['position', 'load', 'current', 'voltage', 'speed', 'lock', 'torque',
         'moving', 'temp', 'pwm', 'present', 'error', 'status'])]
    print(f'总寄存器数: {len(regs)}')
    for r in sorted(interesting):
        print('  ', r)
except Exception as e:
    print('  枚举失败:', e)

print()
print('=== 逐关节读 Present_Current / Lock 等 ===')
for n in names:
    vals = {}
    for reg in ['Present_Current', 'Present_Load', 'Lock', 'Torque_Enable', 'Moving']:
        try:
            vals[reg] = bus.sync_read(reg, [n], normalize=False)[n]
        except Exception as e:
            vals[reg] = f'ERR:{type(e).__name__}'
    print(f'{n:16s} ' + ' '.join(f'{k}={v}' for k, v in vals.items()))

leader.disconnect()
