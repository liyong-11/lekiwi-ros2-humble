

from contextlib import ExitStack

from hardware_tools import connected_bus, load_config, make_leader, preview_tool, tool_parser


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, 'leader'):
        return
    with ExitStack() as stack:
        leader = make_leader(cfg)
        stack.enter_context(connected_bus(leader, handshake=False))

        bus = leader.bus
        names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']

        def snapshot(tag):
            print(f'=== {tag} ===')
            for n in names:
                try:
                    p = bus.sync_read('Present_Position', [n], normalize=False)[n]
                    l = bus.sync_read('Present_Load', [n], normalize=False)[n]
                    s = bus.sync_read('Present_Speed', [n], normalize=False)[n]
                    print(f'{n:16s} pos={p:6d} load={l:6d} speed={s:6d}')
                except Exception as e:
                    print(f'{n:16s} read error: {e}')

        snapshot('初始快照')
        print()
        print('请用力转动 shoulder_pan 关节（肩部水平旋转），转动并停住后按回车...')
        input()
        snapshot('转动后快照')


if __name__ == "__main__":
    main()
