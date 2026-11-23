#!/usr/bin/env python3
"""Generate the Gazebo model of the VinMarine ROV from the numbers below.

Edit ROBOT, then:
    python3 ~/ros2_ws/src/tools/gen_rov_model.py
    cd ~/ros2_ws && colcon build --packages-select rov_bringup

Thruster layout = ArduSub "vectored_6dof" (same order/orientation as the BlueROV2 Heavy):
  1-4 horizontal at 45 deg in the corners, 5-8 vertical.
Gazebo frame: x forward, y left, z up, origin = centre of the frame box.
"""
import math
import os

G = 9.81
RHO = 1000.0  # fresh water

ROBOT = {
    'name': 'vinmarine_rov',
    'size': (0.70, 0.60, 0.50),        # m: length (x), width (y), height (z)
    'mass': 40.0,                       # kg
    'buoyancy_margin': 0.4,             # kg: positive = floats up slowly (safe)
    'com_z': -0.05,                     # m: centre of mass below centre (ballast low)
    'cob_z': 0.05,                      # m: centre of buoyancy above centre (floats high)
    'thrust_fwd_kgf': 7.5,              # max forward thrust per thruster
    'thrust_rev_kgf': 5.0,              # max reverse thrust per thruster
    'drag_cd': 1.0,                     # quadratic drag coefficient for the box faces
    # Thruster positions (x, y, z) in m, ordered as ArduSub motors 1..8
    'thrusters': [
        (0.27, -0.22, 0.0), (0.27, 0.22, 0.0), (-0.27, -0.22, 0.0), (-0.27, 0.22, 0.0),
        (0.20, -0.26, 0.12), (0.20, 0.26, 0.12), (-0.20, -0.26, 0.12), (-0.20, 0.26, 0.12),
    ],
}

# Orientation of each thruster link, its prop mesh/visual pose and spin direction:
# copied from the BlueROV2 Heavy model so ArduSub's motor mixing stays correct.
D90, D45 = math.pi / 2, math.pi / 4
THRUSTER_ORIENT = [
    ((-D90, D90, -D45), 'ccw', (-D90, 0, 0), 1),
    ((-D90, D90, -3 * D45), 'ccw', (-D90, 0, 0), 1),
    ((-D90, D90, D45), 'cw', (D90, 0, 0), -1),
    ((-D90, D90, 3 * D45), 'cw', (D90, 0, 0), -1),
    ((0, 0, 0), 'ccw', (-D90, 0, D90), 1),
    ((0, 0, 0), 'cw', (D90, 0, D90), -1),
    ((0, 0, 0), 'cw', (D90, 0, D90), -1),
    ((0, 0, 0), 'ccw', (-D90, 0, D90), 1),
]


def f(*v):
    return ' '.join(f'{x:.4f}' for x in v)


def box_visual(name, pose, size, rgba):
    c = f(*rgba)
    return f"""      <visual name="{name}">
        <pose>{f(*pose)} 0 0 0</pose>
        <geometry><box><size>{f(*size)}</size></box></geometry>
        <material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>
      </visual>
"""


def frame_visuals(L, W, H):
    """Open aluminium frame: 12 edge rails + electronics tube + float block."""
    r = 0.025
    grey = (0.75, 0.75, 0.78, 1)
    out = []
    for sy in (-1, 1):
        for sz in (-1, 1):
            out.append(box_visual(f'rail_x_{sy}_{sz}', (0, sy * (W - r) / 2, sz * (H - r) / 2),
                                  (L, r, r), grey))
    for sx in (-1, 1):
        for sz in (-1, 1):
            out.append(box_visual(f'rail_y_{sx}_{sz}', (sx * (L - r) / 2, 0, sz * (H - r) / 2),
                                  (r, W, r), grey))
    for sx in (-1, 1):
        for sy in (-1, 1):
            out.append(box_visual(f'post_{sx}_{sy}', (sx * (L - r) / 2, sy * (W - r) / 2, 0),
                                  (r, r, H), grey))
    out.append(box_visual('float_block', (0, 0, H / 2 - 0.06), (L * 0.8, W * 0.7, 0.07),
                          (0.95, 0.75, 0.1, 1)))
    out.append(box_visual('front_marker', (L / 2 - 0.01, 0, 0.05), (0.02, 0.2, 0.1),
                          (0.9, 0.1, 0.1, 1)))
    out.append("""      <visual name="electronics_tube">
        <pose>0 0 0.02 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.1</radius><length>0.45</length></cylinder></geometry>
        <material><ambient>0.6 0.8 0.9 0.6</ambient><diffuse>0.6 0.8 0.9 0.6</diffuse></material>
      </visual>
""")
    return ''.join(out)


def thruster_link(i, pos, orient):
    rpy, spin, vis_rpy, _ = orient
    return f"""    <link name="thruster{i}">
      <pose>{f(*pos, *rpy)}</pose>
      <visual name="prop">
        <pose>0 0 0 {f(*vis_rpy)}</pose>
        <geometry><mesh><uri>model://bluerov2_heavy/meshes/t200_{spin}_prop.dae</uri></mesh></geometry>
      </visual>
      <visual name="housing">
        <geometry><cylinder><radius>0.05</radius><length>0.11</length></cylinder></geometry>
        <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material>
      </visual>
      <inertial>
        <mass>0.002</mass>
        <inertia><ixx>0.001</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.001</iyy><iyz>0</iyz><izz>0.001</izz></inertia>
      </inertial>
    </link>
    <joint name="thruster{i}_joint" type="revolute">
      <parent>base_link</parent>
      <child>thruster{i}</child>
      <axis><xyz>0 0 -1</xyz></axis>
    </joint>
"""


def thruster_plugin(name, i, sign, fmax, fmin):
    return f"""    <plugin filename="gz-sim-thruster-system" name="gz::sim::systems::Thruster">
      <namespace>{name}</namespace>
      <joint_name>thruster{i}_joint</joint_name>
      <thrust_coefficient>{0.02 * sign}</thrust_coefficient>
      <fluid_density>{RHO}</fluid_density>
      <propeller_diameter>0.1</propeller_diameter>
      <velocity_control>true</velocity_control>
      <use_angvel_cmd>false</use_angvel_cmd>
      <max_thrust_cmd>{fmax:.2f}</max_thrust_cmd>
      <min_thrust_cmd>{-fmin:.2f}</min_thrust_cmd>
    </plugin>
"""


def ardupilot_control(name, i, multiplier):
    return f"""      <control channel="{i - 1}">
        <jointName>thruster{i}_joint</jointName>
        <servo_min>1100</servo_min>
        <servo_max>1900</servo_max>
        <type>COMMAND</type>
        <cmd_topic>/model/{name}/joint/thruster{i}_joint/cmd_thrust</cmd_topic>
        <offset>-0.5</offset>
        <multiplier>{multiplier:.2f}</multiplier>
      </control>
"""


def generate(R):
    name = R['name']
    L, W, H = R['size']
    m = R['mass']
    fmax = R['thrust_fwd_kgf'] * G
    fmin = R['thrust_rev_kgf'] * G
    # PWM 1100..1900 -> (0..1 - 0.5) * multiplier = -fmax..+fmax N, reverse clipped to fmin
    multiplier = 2 * fmax

    # Solid box inertia about the centre of mass
    ixx = m / 12 * (W ** 2 + H ** 2)
    iyy = m / 12 * (L ** 2 + H ** 2)
    izz = m / 12 * (L ** 2 + W ** 2)

    # Buoyancy plugin: displaced mass = collision volume * rho. Use a flat box of the robot's
    # footprint whose thickness gives the right volume, centred on the centre of buoyancy.
    volume = (m + R['buoyancy_margin']) / RHO
    buoy_h = volume / (L * W)

    # Quadratic drag 0.5 * rho * Cd * A on each face; rotation scaled by size
    k = 0.5 * RHO * R['drag_cd']
    drag = (-k * W * H, -k * L * H, -k * L * W)
    rot = -k * (max(L, W) ** 5) / 8

    links = ''.join(thruster_link(i + 1, p, THRUSTER_ORIENT[i])
                    for i, p in enumerate(R['thrusters']))
    plugins = ''.join(thruster_plugin(name, i + 1, THRUSTER_ORIENT[i][3], fmax, fmin)
                      for i in range(8))
    controls = ''.join(ardupilot_control(name, i + 1, multiplier) for i in range(8))

    sdf = f"""<?xml version="1.0"?>
<!-- GENERATED by src/tools/gen_rov_model.py - edit the numbers there, not this file.
     {L*100:.0f}x{W*100:.0f}x{H*100:.0f} cm, {m} kg, thrusters {R['thrust_fwd_kgf']} kgf fwd /
     {R['thrust_rev_kgf']} kgf rev, net buoyancy +{R['buoyancy_margin']} kg -->
<sdf version="1.9">
  <model name="{name}">
    <link name="base_link">
      <inertial>
        <pose>0 0 {R['com_z']:.4f} 0 0 0</pose>
        <mass>{m}</mass>
        <inertia><ixx>{ixx:.4f}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{iyy:.4f}</iyy><iyz>0</iyz><izz>{izz:.4f}</izz></inertia>
      </inertial>

{frame_visuals(L, W, H)}
      <!-- Collision volume * 1000 = displaced mass (BuoyancyPlugin) -->
      <collision name="buoyancy_volume">
        <pose>0 0 {R['cob_z']:.4f} 0 0 0</pose>
        <geometry><box><size>{f(L, W, buoy_h)}</size></box></geometry>
      </collision>

      <sensor name="imu_sensor" type="imu">
        <pose>0 0 0 3.14159 0 0</pose>
        <always_on>1</always_on>
        <update_rate>1000.0</update_rate>
      </sensor>
    </link>

    <plugin filename="gz-sim-hydrodynamics-system" name="gz::sim::systems::Hydrodynamics">
      <link_name>base_link</link_name>
      <water_density>{RHO}</water_density>
      <xDotU>0</xDotU><yDotV>0</yDotV><zDotW>0</zDotW>
      <kDotP>0</kDotP><mDotQ>0</mDotQ><nDotR>0</nDotR>
      <xU>-10</xU><yV>-10</yV><zW>-10</zW>
      <kP>-3</kP><mQ>-3</mQ><nR>-3</nR>
      <xUabsU>{drag[0]:.2f}</xUabsU><yVabsV>{drag[1]:.2f}</yVabsV><zWabsW>{drag[2]:.2f}</zWabsW>
      <kPabsP>{rot:.2f}</kPabsP><mQabsQ>{rot:.2f}</mQabsQ><nRabsR>{rot:.2f}</nRabsR>
    </plugin>

{links}
{plugins}
    <plugin name="ArduPilotPlugin" filename="libArduPilotPlugin.so">
      <fdm_addr>127.0.0.1</fdm_addr>
      <fdm_port_in>9002</fdm_port_in>
      <connectionTimeoutMaxCount>5</connectionTimeoutMaxCount>
      <lock_step>1</lock_step>
      <modelXYZToAirplaneXForwardZDown>0 0 0 3.142 0 0</modelXYZToAirplaneXForwardZDown>
      <gazeboXYZToNED>0 0 0 3.142 0 1.571</gazeboXYZToNED>
      <imuName>imu_sensor</imuName>
{controls}    </plugin>
  </model>
</sdf>
"""
    config = f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>VinMarine ROV, {L*100:.0f}x{W*100:.0f}x{H*100:.0f} cm, {m} kg (generated)</description>
</model>
"""
    here = os.path.dirname(os.path.abspath(__file__))
    out_dir = os.path.join(here, '..', 'rov_bringup', 'models', name)
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'model.sdf'), 'w') as fh:
        fh.write(sdf)
    with open(os.path.join(out_dir, 'model.config'), 'w') as fh:
        fh.write(config)

    print(f'Wrote {os.path.normpath(out_dir)}/model.sdf')
    print(f'  thrust per thruster  +{fmax:.1f} N / -{fmin:.1f} N (ArduPilot multiplier {multiplier:.1f})')
    print(f'  buoyancy volume      {volume * 1000:.1f} L  (net +{R["buoyancy_margin"]} kg)')
    print(f'  quadratic drag x/y/z {drag[0]:.0f} / {drag[1]:.0f} / {drag[2]:.0f}, rotation {rot:.1f}')
    v = math.sqrt(4 * fmin * math.cos(D45) / -drag[0])
    print(f'  rough top speed      {v:.2f} m/s forward (limited by reverse-spinning thrusters)')


if __name__ == '__main__':
    generate(ROBOT)
