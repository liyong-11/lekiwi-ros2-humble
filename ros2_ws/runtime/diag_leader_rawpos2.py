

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
        # 底层 rustypot.Bus 对象
        rb = bus._bus
        names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
        ids = [1, 2, 3, 4, 5, 6]

        # 查看 rustypot.Bus 上所有可用方法
        print('=== rustypot.Bus 可用方法（含 raw/present/position 等）===')
        methods = [m for m in dir(rb) if not m.startswith('_') and any(
            k in m.lower() for k in ['position', 'load', 'current', 'speed', 'goal', 'raw', 'tick', 'torque', 'present', 'moving'])]
        for m in sorted(methods):
            print('  ', m)

        print()
        def snap(tag):
            print(f'=== {tag} ===')
            for meth in ['sync_read_raw_present_position', 'sync_read_present_position',
                         'sync_read_goal_position', 'sync_read_raw_goal_position',
                         'sync_read_present_speed', 'sync_read_realtime_tick',
                         'sync_read_present_load', 'sync_read_present_current']:
                if not hasattr(rb, meth):
                    continue
                try:
                    v = getattr(rb, meth)(ids)
                    print(f'  {meth:34s} = {v}')
                except Exception as e:
                    print(f'  {meth:34s} ERR: {type(e).__name__}: {e}')

        snap('初始')
        print()
        print('请用力转动 shoulder_pan（ID=1），转动并停住后按回车...')
        input()
        snap('转动后')


if __name__ == "__main__":
    main()
