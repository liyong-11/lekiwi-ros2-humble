from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)
bus = leader.bus
names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
# 关节名 -> 舵机ID
ids = list(range(1, 7))

def snap(tag):
    print(f'=== {tag} ===')
    try:
        pp = bus.sync_read_present_position(ids)
        print('present_position(抽象):', pp)
    except Exception as e:
        print('present_position ERR:', e)
    try:
        rp = bus.sync_read_raw_present_position(ids)
        print('raw_present_position   :', rp)
    except Exception as e:
        print('raw_present_position ERR:', e)
    try:
        gp = bus.sync_read_goal_position(ids)
        print('goal_position          :', gp)
    except Exception as e:
        print('goal_position ERR:', e)
    try:
        tick = bus.sync_read_realtime_tick(ids)
        print('realtime_tick          :', tick)
    except Exception as e:
        print('realtime_tick ERR:', e)
    try:
        sp = bus.sync_read_present_speed(ids)
        print('present_speed          :', sp)
    except Exception as e:
        print('present_speed ERR:', e)

snap('初始')
print()
print('现在请用力转动 shoulder_pan（ID=1），转动并停住后按回车...')
input()
snap('转动后')

leader.disconnect()
