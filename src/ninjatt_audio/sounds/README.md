# 효과음 파일

`<키>.wav` 이름으로 넣으면 TTS 대신 이 파일이 재생된다.
필요한 키: patrol_start, patrol_done, inspect_ok, inspect_displaced,
inspect_missing, inspect_blocked, inspect_uncertain, alert_abnormal,
recheck_start, nav_failed, cancelled, facility_ok, facility_blocked, facility_uncertain

형식은 16 kHz mono wav 권장:
    ffmpeg -i in.mp3 -ar 16000 -ac 1 alert_abnormal.wav

현재 파일은 `audio_node.py` 의 DEFAULT_PHRASES 문구를 Windows 한국어 음성
(Microsoft Heami)으로 16 kHz mono 로 만든 것이다. espeak-ng 한국어는 알아듣기 어렵다.
파일을 추가·교체한 뒤에는 `colcon build --packages-select ninjatt_audio` 를 다시 해야
install 쪽에 반영된다 (setup.py 가 빌드 시점에 sounds/* 를 읽는다).
