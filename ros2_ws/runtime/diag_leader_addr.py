from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)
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

leader.disconnect()
