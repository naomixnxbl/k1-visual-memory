# Run on the robot: python3 extract_frames.py toolbox_walk2
import os, sys, csv, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
def save(rgb, p):
    try:
        from PIL import Image as P; P.fromarray(rgb).save(p + '.jpg'); return
    except Exception: pass
    try:
        import cv2
        if cv2.imwrite(p + '.jpg', np.ascontiguousarray(rgb[..., ::-1])): return
    except Exception: pass
    with open(p + '.ppm', 'wb') as f:
        f.write(b'P6 %d %d 255\n' % (rgb.shape[1], rgb.shape[0])); f.write(rgb.tobytes())
bag = sys.argv[1]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/boostercamera/head/rgb', '/odom']))
out = bag + '_frames'; os.makedirs(out, exist_ok=True)
od = csv.writer(open(bag + '_odom.csv', 'w', newline=''))
od.writerow(['t', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
i = 0
while r.has_next():
    topic, data, t = r.read_next()
    if topic == '/odom':
        o = deserialize_message(data, Odometry).pose.pose
        od.writerow([t, o.position.x, o.position.y, o.position.z, o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w])
        continue
    if i % 15 == 0:
        m = deserialize_message(data, Image); h, w = m.height, m.width
        a = np.frombuffer(bytes(m.data), np.uint8)
        Y = a[:h*w].reshape(h, w).astype(np.float32)
        uv = a[h*w:h*w*3//2].reshape(h//2, w//2, 2).astype(np.float32) - 128
        U = uv[..., 0].repeat(2, 0).repeat(2, 1); V = uv[..., 1].repeat(2, 0).repeat(2, 1)
        rgb = np.stack([Y + 1.402*V, Y - 0.344*U - 0.714*V, Y + 1.772*U], -1)
        save(np.clip(rgb, 0, 255).astype(np.uint8), f'{out}/{i:05d}_{t}')
    i += 1
print('done', i, 'frames ->', out, '+', bag + '_odom.csv')
