

from contextlib import ExitStack

from hardware_tools import connected_bus, load_config, make_leader, preview_tool, tool_parser

def main():
    parser = tool_parser(__doc__)
    args = parser.parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, 'leader'):
        return
    with ExitStack() as stack:
        leader = make_leader(cfg)
        stack.enter_context(connected_bus(leader, handshake=False))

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


if __name__ == "__main__":
    main()
