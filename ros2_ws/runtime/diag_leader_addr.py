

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
        rb = bus._bus
        names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
        ids = [1, 2, 3, 4, 5, 6]

        def rd_raw(addr, length, label):
            try:
                res = rb.sync_read_raw_with_error(ids, addr, length)
                # res 形如 [(value_or_list, status), ...]
                print(f'  {label} (addr={addr}, len={length}): {res}')
            except Exception as e:
                print(f'  {label} ERR: {type(e).__name__}: {e}')

        def snap(tag):
            print(f'=== {tag} ===')
            rd_raw(56, 2, 'Present_Position(56)')
            rd_raw(58, 2, 'Present_Speed(58)')
            rd_raw(60, 2, 'Present_Load(60)')
            rd_raw(42, 2, 'Goal_Position(42)')
            rd_raw(40, 1, 'Torque_Enable(40)')
            rd_raw(55, 1, 'Lock(55)')

        snap('初始')
        print()
        print('请用力转动 shoulder_pan（ID=1），转动并停住后按回车...')
        input()
        snap('转动后')


if __name__ == "__main__":
    main()
