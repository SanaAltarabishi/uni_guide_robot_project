
<img width="1280" height="720" alt="image" src="https://github.com/user-attachments/assets/69abb95a-3514-46dd-b4d4-e961f259563b" />

## الأوامر

### ملاحظة ة: لتشغيل الأول لأي حدا بينزل المشروع:
```
docker compose build && docker compose up -d
```


###
بشغل **Docker Desktop**، وبعدين من Ubuntu:

```bash
cd ~/guide_robot_project
docker compose up -d
docker compose exec guide_robot /bin/bash
```

### إذا الـ container شغال وبدي terminal تاني
```bash
cd ~/guide_robot_project
docker compose exec guide_robot /bin/bash
```

- `sana@DESKTOP` يعني أنا على WSL (ما فيه ROS).
- `ubuntu@...:/ws$` يعني أنا جوا الـ container.

### إعادة التشغيل والإطفاء (من WSL)
```bash
docker compose restart   # إعادة تشغيل نظيفة
docker compose stop      # إطفاء
docker compose build     # بس إذا غيرت الـ dockerfile
```

### تشغيل المحاكاة (Terminal 1، جوا الـ container)
```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
ros2 launch guide_robot sim.launch.py
```

### عرض الموديل بس (بدون Gazebo)
```bash
cd /ws
source install/setup.bash
ros2 launch guide_robot description.launch.py joint_state_gui:=true
```
إذا الروبوت ما ظهر بـ RViz:
1. بغير `Fixed Frame` من `map` لـ `base_footprint`.
2. `Add` ← `RobotModel` ← `OK`.
3. بحط `Description Topic` = `/robot_description`.
4. بحفظ بـ `Ctrl+S`.

### الفحص (Terminal 2، والمحاكاة شغالة)
```bash
source /ws/install/setup.bash
ros2 node list
ros2 topic info /cmd_vel                         # لازم Twist بس
timeout 20 ros2 topic hz /scan
timeout 20 ros2 topic hz /imu/data
timeout 20 ros2 topic hz /cliff/front_left
timeout 15 ros2 topic echo /safety/lock --once   # false على أرض مستوية
```

### الحركة (Terminal 2)
التوقف عند الدرج **لسا ما بيشتغل**، فبضل بعيدة عنه.

```bash
# لقدام 5 ثواني
timeout 5 ros2 topic pub -r 10 /cmd_vel_teleop geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
# دوران 5 ثواني
timeout 5 ros2 topic pub -r 10 /cmd_vel_teleop geometry_msgs/msg/Twist "{angular: {z: 0.3}}"
# وقوف
ros2 topic pub -t 10 -r 10 /cmd_vel_teleop geometry_msgs/msg/Twist "{}"
```

### فحص الموديل والتوازن
```bash
cd /ws
xacro src/guide_robot/urdf/guide_robot.urdf.xacro > /tmp/r.urdf
check_urdf /tmp/r.urdf
for x in -0.03 -0.15; do
  echo "== battery_x = $x"
  xacro src/guide_robot/urdf/guide_robot.urdf.xacro battery_x:=$x > /tmp/r.urdf
  python3 src/guide_robot/scripts/com_report.py /tmp/r.urdf
done
```

## بنية المشروع
```
src/guide_robot/
├── urdf/     وصف الروبوت (الأبعاد بـ properties.xacro)
├── launch/   description.launch.py , sim.launch.py
├── config/   bridge , twist_mux , safety , ekf , nav2 , dock
├── worlds/   hallway_stair.sdf (ممر فيه درج)
├── scripts/  cliff_safety_node.py , com_report.py
├── rviz/ , tools/
└── package.xml , CMakeLists.txt
```
`build` و `install` و `log` بيتولدوا من `colcon build`.

**الحساسات:** LiDAR واحد، كاميرتين RGB-D (قدام وورا)، 4 sonar، 4 cliff، IMU.

. جربت التوازن:

| battery_x | هامش التوازن | زاوية القلب |
|---|---|---|
| -0.03 | 15.2 cm | 21.7° |
| -0.15 | 13.4 cm | 19.4° |

12. جربت الحركة: الروبوت مشي، بس **وقع عن الدرج** مع إن القفل اشتغل.

## الباقي
- [ ] خلي الروبوت يوقف فعلياً عند الدرج.
- [ ] ابعد حساسات cliff الأمامية لقدام.
- [ ] مكان الـ LiDAR (الجسم حاجب عنه من ورا).
- [ ] الشحن التلقائي.
- [ ] الشكل النهائي (mesh).
