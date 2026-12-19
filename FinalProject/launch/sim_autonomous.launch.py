import os
import math
from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from simple_launch import SimpleLauncher

# 1. Inisialisasi object SimpleLauncher
sl = SimpleLauncher()

# 2. Deklarasi argumen di luar launch_setup
sl.declare_arg('world', default_value=sl.find('banyu_description', 'world_autonomous.sdf', 'worlds'))
sl.declare_arg('use_sim_time', default_value='true')
# JPEG mirrors of the camera topics, for rosbag/labelling and for parity with the pool stack.
sl.declare_arg('compressed', default_value='true')
# target_wall: Sisi dinding tempat payload tergantung (A: Timur, B: Selatan, C: Utara, D: Barat)
sl.declare_arg('target_wall', default_value='D', choices=['A', 'B', 'C', 'D'])
# ArduSub SITL is part of the sim, not the companion stack: it is the vehicle.
sl.declare_arg('sitl', default_value='true')

def launch_setup():
    # --- SETUP GZ_SIM_RESOURCE_PATH & GZ_SIM_SYSTEM_PLUGIN_PATH ---
    pkg_share_path = get_package_share_directory('banyu_description')
    workspace_path = os.path.dirname(pkg_share_path)
    
    gz_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    if workspace_path not in gz_resource_path:
        os.environ['GZ_SIM_RESOURCE_PATH'] = f"{workspace_path}:{gz_resource_path}".strip(':')

    ardupilot_gazebo_path = os.path.expanduser('~/ardupilot_gazebo/build')
    gz_plugin_path = os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    if os.path.exists(ardupilot_gazebo_path) and ardupilot_gazebo_path not in gz_plugin_path:
        os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = f"{ardupilot_gazebo_path}:{gz_plugin_path}".strip(':')
    # ------------------------------------------------

    # 3. Menjalankan Gazebo. '-r' starts the world already running: gz sim opens
    #    paused by default, and a paused world publishes no clock, so every node
    #    downstream sits waiting on sim time and the run looks hung.
    # simple_launch memilih paket Gazebo dari env GZ_VERSION/IGN_VERSION, lalu
    # menebak dari paket 'ros_gz' yang terinstall; tanpa keduanya ia jatuh ke
    # 'ros_ign_gazebo' (shim lama yang tidak di-build). Paksa ke ros_gz_sim.
    os.environ.setdefault('GZ_VERSION', 'harmonic')
    sl.gz_launch(sl.arg('world'), '-r')

    # ROS-Gazebo Bridge Node. sim_suction_manager needs to know where the vehicle
    # and the payload are; both models carry a PosePublisher for exactly that, so
    # the bridge just has to carry those two topics across.
    bridge_args = [
        '/camera_front/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        '/camera_bottom/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/model/vaquita/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/payload/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/vaquita/servo_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/vaquita/suction_attach@std_msgs/msg/Empty]gz.msgs.Empty',
        '/model/vaquita/suction_detach@std_msgs/msg/Empty]gz.msgs.Empty',
        # The DetachableJoint in suction.xacro listens on the *_internal pair,
        # and it listens on the GZ side. sim_suction_manager published its
        # attach on the ROS side of those names with nothing carrying it across,
        # so the pump engaged, the manager reported the payload in range, and
        # the joint was never made. Its startup detach only ever worked because
        # that one shells out to `gz topic` instead of publishing.
        '/model/vaquita/suction_attach_internal@std_msgs/msg/Empty]gz.msgs.Empty',
        '/model/vaquita/suction_detach_internal@std_msgs/msg/Empty]gz.msgs.Empty'
    ]

    sl.node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=bridge_args,
        remappings=[
            ('/camera_front/image_raw', '/front_camera/image_raw'),
            ('/camera_bottom/image_raw', '/bottom_camera/image_raw'),
        ],
        parameters=[{'use_sim_time': sl.arg('use_sim_time')}]
    )

    # Compressed mirrors of both camera streams. Gazebo publishes raw Image
    # only, and the things that consume these frames want JPEG: bag_to_jpegs.py
    # copies CompressedImage out byte for byte and refuses a raw Image, and the
    # pool stack runs the detectors on image_transport:=compressed, so a dataset
    # bagged here is then labelled and trained on exactly the artefacts the real
    # run will feed the model. Two JPEG encodes per frame is the cost; pass
    # compressed:=false for a sim run that does not need them.
    if str(sl.arg('compressed')).lower() == 'true':
        for cam in ('front', 'bottom'):
            sl.node('image_transport', 'republish', name=f'{cam}_camera_compressed',
                    arguments=['raw', 'compressed'],
                    remappings=[
                        ('in', f'/{cam}_camera/image_raw'),
                        ('out/compressed', f'/{cam}_camera/image_raw/compressed'),
                    ],
                    parameters=[{'use_sim_time': sl.arg('use_sim_time')}])

    # 4. Spawn Kolam KKI (Dasar kolam di Z=-0.9, Permukaan air di Z=0.0)
    sl.node('ros_gz_sim', 'create', name='spawn_kolam',
            arguments=[
                '-file', sl.find('banyu_description', 'kolam_kki.sdf', 'urdf'),
                '-name', 'kolam', 
                '-x', '0', '-y', '0', '-z', '-0.9'
            ])

    # 5. Kolam layout, derived from one set of measurements instead of a table of
    #    baked poses. Every wall is the same scene rotated about Z, so the only
    #    per-wall quantity is the inward normal: the direction that points from
    #    the wall the payload hangs on towards the middle of the pool, which is
    #    also the direction the ROV looks in.
    pi = math.pi
    inward = {
        'A': (-1.0, 0.0),   # Pipa 0 / Dinding Timur (+X)
        'B': (0.0, 1.0),    # Pipa 1 / Dinding Selatan (-Y)
        'C': (0.0, -1.0),   # Pipa 2 / Dinding Utara (+Y)
        'D': (1.0, 0.0),    # Pipa 3 / Dinding Barat (-X)
    }

    # pipa.stl: a vertical mast with a horizontal 25 mm hook bar at its foot.
    # The bar runs along the model's -Y and reaches 37.5 mm from the mast axis,
    # so the mast has to be yawed to put that bar on the pool's inward normal.
    PIPE_DIST = 2.45          # mast axis, metres from the pool centre
    HOOK_Z = -0.45            # bar axis in world Z, i.e. 0.5 m off the pool floor
    HOOK_R = 0.0125           # bar radius; the bar tip is 37.5 mm from the mast axis

    # payload.dae, in its own frame: +X is the plate's face normal AND the axis
    # of the 30 mm hanging hole, +Z runs up the 100 mm plate, the 50 mm width is
    # along Y, and the 30 mm L-foot sticks out along +X from the bottom edge.
    # The QR is not a sticker to be added - it is modelled into the mesh, as
    # 40 mm of black and white geometry on the +X face, centred 13 mm below the
    # plate's middle. That face is the one that has to look at the ROV, which is
    # what fixes the plate's yaw below; hanging it the other way round points the
    # only thing the vision has to work with at the wall.
    # The hole centre sits at:
    HOLE_LOCAL = (0.003, 0.0, 0.030)
    HOLE_R = 0.015
    # Hung on the bar, the hole's top inner edge rests on the bar's top, so the
    # hole centre ends up one radius-difference below the bar axis.
    HOLE_SAG = HOLE_R - HOOK_R
    # How far out along the bar the plate hangs, measured from the mast axis.
    # Pushed most of the way on: the L-foot points at the ROV, not at the wall,
    # so nothing on the plate fouls the mast and it can sit where a plate someone
    # actually hung would sit. The bar reaches 37.5 mm, so this also leaves the
    # whole length of it for the unhooking pull to slide the plate along.
    HOOK_OUT = 0.005

    # The plate faces the ROV: flat side vertical, QR face along the pool's
    # inward normal. The L-foot comes with it and ends up pointing at the ROV;
    # that is not a choice, the foot and the QR are on the same side of the
    # plate. See the note in the mission tree about clearing it.
    #
    # Standoff for the ROV. Centering holds station until it can actually see the
    # marker, so the run has to start inside reading range of it - starting
    # further back is not "safer", it is a phase that never begins.
    # Measured against the real detector in this pool, on the payload's own
    # 40 mm QR: zbar reads it out to about 0.55 m from the lens and gets nothing
    # by 0.66 m. The dive also carries the vehicle ~8 cm further out before
    # centering even starts, so the start has to leave room for that: 0.45 m of
    # standoff puts the lens 0.26 m off the plate, and still inside range after
    # the dive. Which is also where Misi 4 leaves it - near the wall, not across
    # the pool from it.
    ROV_STANDOFF = 0.45
    ROV_Z = -0.12             # floats here with ~92 % of the hull submerged

    for i, side in enumerate(('A', 'B', 'C', 'D')):
        nx, ny = inward[side]
        sl.node('ros_gz_sim', 'create', name=f'spawn_pipa_{i}',
                arguments=[
                    '-file', sl.find('banyu_description', 'comp_pipe.sdf', 'urdf'),
                    '-name', f'pipa_{i}',
                    '-x', str(-PIPE_DIST * nx), '-y', str(-PIPE_DIST * ny), '-z', str(HOOK_Z),
                    '-R', '0', '-P', '0', '-Y', str(math.atan2(ny, nx) + pi / 2)
                ])

    # 6. Poses for the target wall.
    target = str(sl.arg('target_wall'))
    nx, ny = inward[target]
    inward_yaw = math.atan2(ny, nx)

    # Hole centre on the bar, then back out to the model origin. The plate's +X
    # is the INWARD normal - that is the face carrying the QR - so the model yaw
    # is just the inward yaw, and the hole's own offset comes off along it.
    hole = (-PIPE_DIST * nx + HOOK_OUT * nx,
            -PIPE_DIST * ny + HOOK_OUT * ny,
            HOOK_Z - HOLE_SAG)
    payload = {
        'x': 0.0,
        'y': 0.0,
        'z': hole[2] - HOLE_LOCAL[2],
        'R': 0.0, 'P': 0.0, 'Y': inward_yaw,
    }
    rov = {
        'x': (-PIPE_DIST + ROV_STANDOFF) * nx,
        'y': (-PIPE_DIST + ROV_STANDOFF) * ny,
        'z': ROV_Z,
        'R': 0.0, 'P': 0.0, 'Y': inward_yaw + pi,   # stood off inboard, looking back at the wall
    }

    # 7. Spawn Payload Terpasang / Ngehook pada Ujung Pipa Dinding
    sl.node('ros_gz_sim', 'create', name='spawn_payload_hook',
            arguments=[
                '-file', sl.find('banyu_description', 'payload.sdf', 'urdf'),
                '-name', 'payload',
                '-x', str(payload['x']), '-y', str(payload['y']), '-z', str(payload['z']),
                '-R', str(payload['R']), '-P', str(payload['P']), '-Y', str(payload['Y'])
            ])

    # Spawn the backdrop directly below the computed payload pose.
    sl.node('ros_gz_sim', 'create', name='spawn_backdrop_hitam',
            arguments=[
                '-file', sl.find('banyu_description', 'backdrop_hitam.sdf', 'urdf'),
                '-name', 'backdrop_hitam',
                '-x', str(payload['x']), '-y', str(payload['y']),
                '-z', str(payload['z'] - 0.10),
                '-R', '0', '-P', '0', '-Y', str(payload['Y'])
            ])

    # 8. Spawn ROV (Vaquita) Tegak Normal di Permukaan Air Menghadap Dinding Target
    # RSP: robot_description wajib ParameterValue(value_type=str). simple_launch
    # membungkus output xacro dalam kutip YAML tunggal, yang gagal di-parse saat
    # XML mengandung apostrof (mis. "vaquita's" di komentar suction.xacro).
    urdf_xacro = Command(['xacro ', sl.find('banyu_description', 'vaquita.xacro', 'urdf')])
    sl.node('robot_state_publisher', name='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(urdf_xacro, value_type=str)}])
    sl.node('ros_gz_sim', 'create', name='ROV_KKI',
            arguments=[
                '-topic', 'robot_description',
                '-name', 'vaquita',
                '-x', str(rov['x']), '-y', str(rov['y']), '-z', str(rov['z']),
                '-R', str(rov['R']), '-P', str(rov['P']), '-Y', str(rov['Y'])
            ])

    # gz-sim 8 DetachableJoint auto-attaches on load and gz transport does not latch,
    # so a one-shot detach races the plugin's subscribe. sim_suction_manager retries it
    # (20x @ 0.2s) and also owns the GRIP->attach the mission needs later.
    sl.node('banyu_description', 'sim_suction_manager.py', name='sim_suction_manager')

    # 9. ArduSub SITL, talking to the ArduPilotPlugin in vaquita.xacro on 9002/9003.
    #
    # -f vectored is load-bearing. The obvious-looking 'vectored_6dof' frame is
    # ArduSub FRAME_CONFIG 2, an EIGHT-thruster airframe; this vehicle has six.
    # On that frame ArduSub sends a large share of every command to motors 7 and
    # 8, which do not exist in the model, and the vehicle ends up sluggish in a
    # way that looks like bad tuning rather than a wrong frame. banyu_ardusub.parm
    # also pins FRAME_CONFIG 1, but --add-param-file cannot override a value the
    # frame's own defaults file already set, so the frame has to be right here.
    if str(sl.arg('sitl')).lower() != 'true':
        return sl.launch_description()

    sitl = os.path.expanduser('~/ardupilot/Tools/autotest/sim_vehicle.py')
    if not os.path.exists(sitl):
        print('[sim_autonomous.launch] %s not found, skipping SITL' % sitl)
        return sl.launch_description()

    sl.add_action(ExecuteProcess(
        cmd=[sitl, '-v', 'ArduSub', '-f', 'vectored', '--model', 'JSON',
             '--no-mavproxy', '-w',
             '--add-param-file=' + os.path.join(pkg_share_path, 'config', 'banyu_ardusub.parm')],
        output='screen'))

    return sl.launch_description()

generate_launch_description = sl.launch_description(opaque_function=launch_setup)
