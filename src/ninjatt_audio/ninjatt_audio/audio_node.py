"""음성/효과음 노드 (필수 요건 7).

/ninjatt/audio/play (std_msgs/String) 으로 키를 받아 재생한다.
  ros2 topic pub --once /ninjatt/audio/play std_msgs/String "{data: 'alert_abnormal'}"

재생 순서
  1) sounds/<key>.wav 가 있으면 aplay 로 재생
  2) 없으면 config 의 문구를 TTS(espeak-ng) 로 읽는다

Wi-Fi 없이 동작해야 하므로 클라우드 TTS 는 쓰지 않는다. (필수 요건 6)
"""

from __future__ import annotations

import os
import shutil
import subprocess
import threading
import tempfile

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

DEFAULT_PHRASES = {
    'patrol_start': '소화기 순찰을 시작합니다',
    'patrol_done': '순찰을 완료했습니다',
    'inspect_ok': '정상',
    'inspect_displaced': '경고. 소화기가 제자리에 없습니다',
    'inspect_missing': '경고. 소화기를 찾을 수 없습니다',
    'inspect_blocked': '경고. 소화기 앞이 막혀 있습니다',
    'inspect_uncertain': '확인이 필요합니다. 재점검 대상입니다',
    'alert_abnormal': '이상이 감지되었습니다',
    'facility_ok': '통행로 정상입니다',
    'facility_blocked': '경고. 비상 통행로 앞에 적치물이 있습니다',
    'facility_uncertain': '시설물 확인이 필요합니다. 재점검 대상입니다',
    'recheck_start': '이상 지점을 다시 점검합니다',
    'nav_failed': '경로 이동에 실패했습니다',
    'cancelled': '임무를 중단하고 정지합니다',
}


class AudioNode(Node):

    def __init__(self) -> None:
        super().__init__('audio')
        self.declare_parameter('sounds_dir', '')
        self.declare_parameter('tts_enabled', True)
        self.declare_parameter('tts_voice', 'ko')
        self.declare_parameter('tts_speed', 150)

        self._sounds_dir = str(self.get_parameter('sounds_dir').value)
        self._tts = bool(self.get_parameter('tts_enabled').value)
        self._voice = str(self.get_parameter('tts_voice').value)
        self._speed = int(self.get_parameter('tts_speed').value)

        self._has_aplay = shutil.which('aplay') is not None
        self._has_espeak = shutil.which('espeak-ng') is not None
        if not self._has_aplay:
            self.get_logger().warn('aplay 없음: sudo apt install alsa-utils')
        if self._tts and not self._has_espeak:
            self.get_logger().warn('espeak-ng 없음: sudo apt install espeak-ng')

        self._busy = threading.Lock()
        self.create_subscription(String, '/ninjatt/audio/play', self._on_play, 10)
        self.get_logger().info('audio 준비 완료 (sounds_dir=%s)' % self._sounds_dir)

    def _on_play(self, msg: String) -> None:
        key = msg.data.strip()
        if not key:
            return
        threading.Thread(target=self._play, args=(key,), daemon=True).start()

    def _play(self, key: str) -> None:
        # 겹쳐 재생하면 알아들을 수 없다. 재생 중이면 건너뛴다.
        if not self._busy.acquire(blocking=False):
            self.get_logger().debug('재생 중이라 건너뜀: %s' % key)
            return
        try:
            wav = os.path.join(self._sounds_dir, key + '.wav') if self._sounds_dir else ''
            if wav and os.path.exists(wav) and self._has_aplay:
                # TTS 와 같은 장치로 낸다. 기본 장치는 LIMO 스피커가 아닐 수 있다.
                subprocess.run(['aplay', '-D', 'plughw:1,3', '-q', wav],
                               timeout=15, check=False)
                return

            # if self._tts and self._has_espeak:
            #     phrase = DEFAULT_PHRASES.get(key, key)
            #     subprocess.run(['espeak-ng', '-v', self._voice, '-s', str(self._speed),
            #                     phrase], timeout=15, check=False)
            #     return
            #code edit
            if self._tts and self._has_espeak:
                phrase = DEFAULT_PHRASES.get(key, key)

                with tempfile.NamedTemporaryFile(
                    suffix='.wav',
                    delete=False
                ) as temp_file:
                    tts_wav_path = temp_file.name

                try:
                    # espeak-ng는 음성을 직접 출력하지 않고,
                    # 임시 WAV 파일을 생성한다.
                    subprocess.run(
                        [
                            'espeak-ng',
                            '-v',
                            self._voice,
                            '-s',
                            str(self._speed),
                            '-w',
                            tts_wav_path,
                            phrase
                        ],
                        timeout=15,
                        check=True
                    )

                    # LIMO 모니터 내장 스피커:
                    # Jetson HDMI card 1 / device 3
                    subprocess.run(
                        [
                            'aplay',
                            '-D',
                            'plughw:1,3',
                            '-q',
                            tts_wav_path
                        ],
                        timeout=15,
                        check=True
                    )

                finally:
                    if os.path.exists(tts_wav_path):
                        os.remove(tts_wav_path)

                return

            self.get_logger().warn('재생할 수단이 없다: %s' % key)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error('재생 실패 (%s): %s' % (key, exc))
        finally:
            self._busy.release()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AudioNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
