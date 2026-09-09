# RViz 설정

`ninjatt.rviz` 를 여기에 넣으면 navigation.launch.py 의 rviz_config 기본값을
이쪽으로 바꾼다. 지금은 벤더 것(wego/rviz/navigation.rviz)을 쓴다.

로봇에서 만든 설정을 옮기려면:

    cp ~/ninjatt_rviz_backup.rviz ~/wego_ws/src/ninjatt_navigation/rviz/ninjatt.rviz

시연용으로 담아두면 좋은 디스플레이:
  Map(ninjatt_service) / LaserScan / Amcl Particle Swarm / TF
  MarkerArray(점검 결과 마커) / Image(/ninjatt/detections/debug_image)
