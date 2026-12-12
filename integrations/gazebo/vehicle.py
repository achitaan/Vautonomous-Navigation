"""Metric SDF for the Cedar compact. The model origin is the rear axle at road height."""

from math import asin, pi, tan
import os

WHEELBASE = 2.4
TRACK = 1.56
# Fortress uses wheelbase/sin(limit) for its minimum radius. The driver
# and Twist bridge use the virtual bicycle angle (wheelbase/tan(angle)).
STEERING_LIMIT = asin(tan(.52))
RADIUS = .315


def appearance(rgb):
    emission = f'<emissive>{rgb} 1</emissive>' if rgb in ('1 1 1','1 0.01 0','1 .64 0','.01 1 .018') else ''
    return f'<material>{emission}<ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>'


def box(name, pose, dimensions, color):
    return f"""<visual name="{name}"><pose>{pose}</pose>
        <geometry><box><size>{dimensions}</size></box></geometry>{appearance(color)}</visual>"""


def mesh(name, asset, color, pose="0 0 0 0 0 0"):
    return (f'<visual name="{name}"><pose>{pose}</pose><geometry><mesh>'
            f'<uri>file:///ws/meshes/{asset}.obj</uri></mesh></geometry>'
            f'{appearance(color)}</visual>')


def body(paint):
    result = mesh('shell','coachwork',paint)
    result += mesh('glass','windows','.036 .102 .144')
    result += mesh('roof','canopy',paint)
    for side, y in [('l',1),('r',-1)]:
        result += box('head_'+side,f'3.29 {y*.54} .678 0 0 {-y*.15}', '.148 .32 .105', '.96 .92 .74')
        result += box('tail_'+side,f'-.758 {y*.58} .714 0 0 0', '.078 .29 .126', '.65 .025 .016')
        result += box('pillar_'+side,f'.78 {y*.74} 1.136 0 0 .0', '.108 .035 .443', '.018 .032 .039')
        result += box('rearpost_'+side,f'-.357 {y*.724} 1.117 0 .46 0', '.144 .06 .496', paint)
        result += box('rake_'+side,f'1.996 {y*.716} 1.088 0 -.976 0', '.083 .075 .78', paint)
        result += box('mirror_'+side,f'1.96 {y*.874} 1.013 0 0 0', '.164 .232 .097', paint)
        result += box('sill_'+side,f'1.2 {y*.863} .326 0 0 0', '1.66 .022 .089', '.041 .053 .065')
        result += box('handle_'+side,f'1.12 {y*.865} .76 0 0 0', '.176 .025 .032', '.39 .43 .46')
    result += box('plate','-.798 0 .56 0 0 0','.025 .413 .128','.94 .83 .57')
    result += box('grille','3.348 0 .554 0 0 0','.026 .836 .18','.011 .019 .027')
    result += box('chrome','3.366 0 .609 0 0 0','.018 .835 .017','.56 .64 .66')
    result += box('intake','3.351 0 .413 0 0 0','.036 1.26 .075','.021 .031 .044')
    return result


def stereo(side, y):
    return f"""
    <sensor name="{side}" type="camera">
      <pose relative_to="__model__">2.5 {y} 1.25 0 0 0</pose>
      <always_on>true</always_on><update_rate>10</update_rate>
      <topic>/gazebo/{side}/image_raw</topic>
      <camera>
        <camera_info_topic>/gazebo/{side}/camera_info</camera_info_topic>
        <optical_frame_id>{side}_optical</optical_frame_id>
        <horizontal_fov>{pi / 2}</horizontal_fov>
        <image><width>960</width><height>540</height><format>R8G8B8</format></image>
        <clip><near>0.2</near><far>240</far></clip>
        <lens><intrinsics><fx>480</fx><fy>480</fy><cx>480</cx><cy>270</cy><s>0</s></intrinsics></lens>
      </camera>
    </sensor>"""


def spectator():
    """Optional, render-only chase view. Never belongs to the stereo rig."""
    if os.environ.get("VD_SPECTATOR") != "1":
        return ""
    return """
    <sensor name="spectator" type="camera">
      <pose relative_to="__model__">-7.5 -1.3 3.65 0 .22 .15</pose>
      <always_on>true</always_on><update_rate>10</update_rate>
      <topic>/gazebo/spectator/image_raw</topic>
      <camera>
        <camera_info_topic>/gazebo/spectator/camera_info</camera_info_topic>
        <optical_frame_id>spectator_optical</optical_frame_id>
        <horizontal_fov>1.3</horizontal_fov>
        <image><width>1280</width><height>720</height><format>R8G8B8</format></image>
        <clip><near>.2</near><far>480</far></clip>
      </camera>
    </sensor>"""


def wheel(axle, side, x, y):
    key = axle + '_' + side
    pivot = key + '_pivot'
    front = axle == 'front'
    pos = f'{x} {y} {RADIUS}'
    tire = '<geometry><cylinder><radius>.315</radius><length>.195</length></cylinder></geometry>'
    result = ''
    if front:
        result += f"""
        <link name="{pivot}"><pose>{pos} 0 0 0</pose>
          <inertial><mass>3</mass><inertia><ixx>.02</ixx><iyy>.02</iyy><izz>.03</izz></inertia></inertial>
        </link>
        <joint name="{key}_steer" type="revolute"><parent>chassis</parent><child>{pivot}</child>
          <axis><xyz>0 0 1</xyz><limit><lower>-.68</lower><upper>.68</upper>
            <velocity>1.9</velocity><effort>1900</effort></limit></axis></joint>"""
    return result + f"""
    <link name="{key}"><pose>{pos} {-pi/2} 0 0</pose>
      <inertial><mass>17</mass><inertia><ixx>.48</ixx><iyy>.48</iyy><izz>.84</izz></inertia></inertial>
      <visual name="tyre">{tire}{appearance('.028 .034 .044')}</visual>
      {mesh('hub','alloy','.64 .7 .71')}
      <collision name="tread">{tire}<surface><friction><ode>
        <mu>.95</mu><mu2>1</mu2><fdir1>0 0 1</fdir1></ode></friction></surface></collision>
    </link>
    <joint name="{key}_drive" type="revolute"><parent>{pivot if front else 'chassis'}</parent>
      <child>{key}</child><axis><xyz>0 0 1</xyz></axis>
    </joint>"""


def car(x, y, z, yaw):
    return f"""
    <model name="cedar" canonical_link="chassis"><pose>{x} {y} {z+.012} 0 0 {yaw}</pose>
      <link name="chassis">
        <inertial><pose>1.26 0 .52 0 0 0</pose>
          <mass>1040</mass><inertia><ixx>384</ixx><iyy>1430</iyy><izz>1630</izz></inertia></inertial>
        <collision name="body"><pose>1.28 0 .75 0 0 0</pose>
          <geometry><box><size>4.15 1.73 .95</size></box></geometry></collision>
        {body('.015 .55 .59')}
        {box('stereo', '2.47 0 1.20 0 0 0', '.07 .54 .11', '.045 .054 .072')}
        {stereo('left', .2)}{stereo('right', -.2)}{spectator()}
      </link>
      {wheel('rear','left',0,TRACK/2)}{wheel('rear','right',0,-TRACK/2)}
      {wheel('front','left',WHEELBASE,TRACK/2)}{wheel('front','right',WHEELBASE,-TRACK/2)}
      <plugin filename="ignition-gazebo-ackermann-steering-system" name="gz::sim::systems::AckermannSteering">
        <left_joint>front_left_drive</left_joint><left_joint>rear_left_drive</left_joint>
        <right_joint>front_right_drive</right_joint><right_joint>rear_right_drive</right_joint>
        <left_steering_joint>front_left_steer</left_steering_joint>
        <right_steering_joint>front_right_steer</right_steering_joint>
        <wheel_base>{WHEELBASE}</wheel_base><kingpin_width>{TRACK}</kingpin_width>
        <wheel_separation>{TRACK}</wheel_separation><steering_limit>{STEERING_LIMIT}</steering_limit>
        <wheel_radius>{RADIUS}</wheel_radius><min_velocity>-3</min_velocity><max_velocity>10</max_velocity>
        <min_acceleration>-6</min_acceleration><max_acceleration>2.5</max_acceleration>
        <topic>/cmd_vel</topic>
      </plugin>
    </model>"""


def actor(name, person, index):
    if person:
        geometry = box('jacket', '0 0 1 0 0 0', '.37 .48 .8', '.84 .018 .68')
        geometry += box('head', '0 0 1.56 0 0 0', '.28 .3 .32', '.74 .5 .33')
        for i, y in enumerate([-.14, .14]):
            geometry += box('leg'+str(i), f'0 {y} .34 0 0 0', '.17 .16 .68', '.033 .06 .17')
        volume, offset = '.42 .48 1.72', '0 0 .86'
    else:
        paints = ['1 .21 .004', '.016 .107 .91', '1 .25 .008', '.012 .081 .72']
        geometry = body(paints[index % len(paints)])
        for i, x in enumerate([0, WHEELBASE]):
            for j, y in enumerate([-.78, .78]):
                geometry += f"""<visual name="tyre{i}{j}"><pose>{x} {y} .315 1.5708 0 0</pose>
                  <geometry><cylinder><radius>.315</radius><length>.21</length></cylinder></geometry>
                  {appearance('.02 .025 .035')}</visual>"""
                geometry += mesh(f'alloy{i}{j}','alloy','.58 .63 .66',f'{x} {y} .315 1.5708 0 0')
        volume, offset = '4.15 1.77 1.1', '1.28 0 .75'
    return f"""<model name="{name}"><static>true</static><pose>{index*6} 0 -80 0 0 0</pose>
     <link name="actor">{geometry}<collision name="body"><pose>{offset} 0 0 0</pose>
      <geometry><box><size>{volume}</size></box></geometry></collision></link></model>"""
