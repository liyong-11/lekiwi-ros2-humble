from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/ttyACM0',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)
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

leader.disconnect()
