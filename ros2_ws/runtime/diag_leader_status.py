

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
        rb = bus._bus
        names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
        ids = [1, 2, 3, 4, 5, 6]

        def snap(tag):
            print(f'=== {tag} ===')
            # 方式1: lerobot 抽象读
            try:
                d = bus.sync_read('Present_Position', names, normalize=False)
                print('  lerobot Present_Position:', {k: v for k, v in d.items()})
            except Exception as e:
                print('  lerobot Present_Position ERR:', e)
            # 方式2: rustypot 底层 register 读（小写名）
            try:
                raw = rb.sync_read_register_with_error(ids, 'present_position', retries=0)
                print('  rustypot present_position:', raw)
            except Exception as e:
                print('  rustypot present_position ERR:', type(e).__name__, e)
            # status
            try:
                st = rb.sync_read_register_with_error(ids, 'status', retries=0)
                print('  status:', st)
            except Exception as e:
                print('  status ERR:', type(e).__name__, e)
            # present_current
            try:
                pc = rb.sync_read_register_with_error(ids, 'present_current', retries=0)
                print('  present_current:', pc)
            except Exception as e:
                print('  present_current ERR:', type(e).__name__, e)

        snap('初始')
        print()
        print('请用力转动 shoulder_pan（ID=1），转动并停住后按回车...')
        input()
        snap('转动后')


if __name__ == "__main__":
    main()
