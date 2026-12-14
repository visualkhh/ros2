# 로봇 Pi 카메라 인식 점검 (CSI 카메라 · RealSense D435)

2026-12-02 실측. Pi에 **CSI 카메라(넓적한 리본 케이블)** 를 새로 달고 인식되는지 `ssh pak`으로 확인한 기록.
읽기 전용 점검이다 (`config.txt` 수정·재부팅 없음).

관련: [README](README.md) · [RealSense D435](../realsense-D435/README.md) · [AI 접근(sudo)](../ai/ai-passwordless-robot-access.md)

## 0. 갱신 (2026-12-02, 케이블 재연결 후) — 인식됨

카메라는 **IMX219 (Camera Module V2, 8MP)**. 아래 1~3장은 처음 점검 결과(인식 안 됨)로 남긴다.

1. 케이블을 다시 꽂고 재부팅 → 자동 감지(`camera_auto_detect=1`)는 여전히 `csi@7e801000 disabled`.
2. `config.txt` 에 `camera_auto_detect=0` + `dtoverlay=imx219` 를 직접 지정 (원본은 `config.txt.bak-before-imx219`).
   - 이때 첫 재부팅은 `imx219 10-0010: failed to read chip id` / `probe … failed with error -121` (센서 무응답 = 케이블).
3. 케이블을 다시 꽂고 재부팅 → `/dev/video0: unicam-image` 생성, `/sys/bus/i2c/devices/10-0010/driver` = `imx219`, probe 오류 없음.

영상 캡처는 아직 못 봤다. Ubuntu 에는 `rpicam-apps` 가 없어 apt 로 설치해야 한다 (후보 1.11.1). 엔진은 `rpicam-vid --codec mjpeg` 를 자식 프로세스로 띄워 JPEG 를 받는다.

### 엔진 노드

srf-examples `recycling-ws/engine`: `hardwares/picamera/pi_camera.*`(Hardware) · `sensors/picamera/pi_camera_sensor.*`(Sensor).
`srf_recycling_ws_real` 은 **기본으로** Pi 카메라를 켠다 (`--no-pi-camera` 또는 `SRF_RECYCLING_WS_PI_CAMERA=0` 으로 끈다. 카메라나 `rpicam-vid` 가 없으면 한 번 알리고 2 s 마다 다시 시도한다). 토픽 `pi_camera/image_raw` (Image, encoding=jpeg, 기본 400x300@15 (4:3)) 와 diagnostics `Pi Camera` 를 발행한다.
viz-web 의 Camera 탭에 `Pi Camera` pane 이 있다.

## 1. 결론 (처음 점검)

| 카메라 | 연결 | 인식 |
|---|---|---|
| RealSense D435 | USB | **인식됨** (`/dev/video0~5`, `uvcvideo`가 `8086:0b07` 발견) |
| Pi CSI 카메라 | CSI 리본 케이블 | **인식 안 됨** — 부팅 때 펌웨어가 센서를 못 찾아 CSI 가 꺼져 있다 |

CSI 쪽은 소프트웨어 문제가 아니라 **센서 감지 실패**(대개 물리 연결)로 본다. 영상이 실제로 나오는지는 아직 보지 못했다.

## 2. 확인한 것

보드: Raspberry Pi 4 Model B (Pi 4 는 `rp1-cfe` 가 아니라 `bcm2835-unicam` 을 쓴다). 점검 시점은 재부팅 직후(부팅 2분).

| 항목 | 명령 | 결과 |
|---|---|---|
| 비디오 장치 | `/sys/class/video4linux/*/name` | RealSense ×6 + `bcm2835-codec`·`bcm2835-isp`·`rpi-hevc-dec` 뿐. **센서(unicam) 노드 없음** |
| 커널 로그 | `dmesg`, `journalctl -k` | `imx`·`ov5647`·`unicam` 관련 줄 없음 (오류 메시지도 없음 = 센서를 아예 시도하지 않음) |
| 디바이스 트리 | `/proc/device-tree/soc/csi@7e801000/status`, `i2c0mux/status` | **둘 다 `disabled`** (카메라가 감지되면 펌웨어가 켠다) |
| 부팅 설정 | `/boot/firmware/config.txt` | `camera_auto_detect=1` (이미 켜져 있음) |
| 드라이버 | `modinfo bcm2835_unicam`, `drivers/media/i2c` | `bcm2835-unicam`, `imx219`·`imx477`·`imx708`·`ov5647` 등 설치돼 있음 |
| 도구 | `rpicam-hello`, `v4l2-ctl`, `i2cdetect` | 설치 안 됨 (Ubuntu Server 이미지) |

`vcgencmd get_camera` 는 `/dev/vcio` 권한이 없어 실패했다 (Ubuntu 는 vcgencmd 도 기본 구성이 다르다).

## 3. 다음에 확인할 것

CSI 가 `disabled` 이면 센서가 I2C 로 응답하지 않은 것이다.

1. **리본 케이블 방향** — Pi 4 의 CSI 커넥터는 HDMI 포트와 오디오 잭 사이. 금속 접점이 **HDMI 쪽**을 향해야 한다. 카메라 보드 쪽 커넥터도 접점 방향을 맞춘다.
2. 끝까지 꽂았는지, 검은 잠금 탭을 닫았는지.
3. **CSI(CAMERA) 포트**인지 (옆의 DSI 디스플레이 포트가 아니다).
4. 케이블 규격 — Pi 4 는 **15핀**. Pi 5 용 22핀 케이블은 그대로 못 쓴다.
5. 순정이 아닌 카메라(호환품)는 자동 감지가 안 될 수 있다 → 모델을 알아 `/boot/firmware/config.txt` 에 직접 지정한다 (`sudo`·재부팅 필요).
   ```
   camera_auto_detect=0
   dtoverlay=imx219      # v2 예시. 모델별: ov5647(v1) · imx219(v2) · imx477(HQ) · imx708(v3)
   ```
   Ubuntu 이미지는 `os_prefix=current/` 라서 오버레이 파일 위치를 먼저 확인한다 (`/boot/firmware/current/overlays/`). 이 경로는 아직 확인하지 못했다.

다시 꽂고 재부팅한 뒤, 같은 표(2장)를 다시 확인한다. 센서가 잡히면 `csi@7e801000` 이 `okay` 가 되고 unicam 의 `/dev/video*` 와 `/dev/media*` 가 생긴다.

## 4. 점검 명령

```bash
ssh pak '
  for d in /sys/class/video4linux/video*; do echo "$(basename $d): $(cat $d/name)"; done
  for n in /proc/device-tree/soc/csi@7e801000 /proc/device-tree/soc/i2c0mux; do echo "$n $(tr -d "\0" < $n/status)"; done
  sudo journalctl -b -k --no-pager | grep -i -E "unicam|csi|imx|ov5647"
'
```
