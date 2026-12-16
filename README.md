Çalışma anı // Working moment
https://youtu.be/ymF_xKbrUUs?si=l09W88sZiYQe9Vtn 

HSV değerleri kullanılarak renkli nesnelerin tespiti ve takibi yapılmaktadır. Nesne tespit edilemediğinde robot kendi etrafında dönmektedir. Tespitin sağlanabilmesi için HSV değerlerini değiştirmeniz gerekmektedir. Tespit gerçekleştiği an robot nesneye doğru ilerleyecektir. 
İyi eğlenceler!!

Detection and tracking of colored objects using HSV values. When no object is detected, the robot rotates on its own axis. You must change the HSV values to enable detection. The moment detection occurs, the robot will move towards the object. 
Have fun!!


## Kurulum ve çalıştırma / Build and run

ROS 2 Humble, `turtlebot3_gazebo` ve `gazebo_ros` gerekir. `nesne_takip` klasörünü workspace'inizin `src/` dizinine koyun.
*Requires ROS 2 Humble, `turtlebot3_gazebo` and `gazebo_ros`. Put `nesne_takip` into your workspace's `src/`.*

```bash
colcon build --packages-select nesne_takip
source install/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch nesne_takip renk_tespit_ilerle.launch.py
# ayrı terminallerde / in separate terminals
ros2 run nesne_takip tespit_ayar
ros2 run nesne_takip control
```

## Üçüncü taraf kod / Third-party code

`launch/` altındaki dosya ROBOTIS TurtleBot3 örneğinden uyarlanmıştır ve Apache-2.0 lisansını korur.
*The file in `launch/` is adapted from ROBOTIS TurtleBot3 and remains under Apache-2.0.*
