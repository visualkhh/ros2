# Ubuntu 노트북 NVIDIA GPU 전력 한도(50W) 풀기 — `nvidia-powerd` (Dynamic Boost)

학습 서버 `pa200`(Lenovo Legion Pro 5 16IAX10 · RTX 5060 Laptop GPU)에서 GPU가 **50W에 걸려** 제 속도가 안 나오던 것을
푼 기록. 결론부터: **드라이버 문제가 아니라 `nvidia-powerd` 서비스가 등록·실행되지 않아서**였고, 서비스를 등록하고 D-Bus 정책
파일 하나를 넣으면 한도가 **50W → 115W**로 올라간다.

| 항목 | 값 |
|---|---|
| 기기 | Lenovo Legion Pro 5 16IAX10 (`/sys/class/dmi/id/product_version`), RAM 30GB, 24코어 |
| OS · 커널 | Ubuntu 24.04.5 LTS · 7.0.0-31-generic |
| GPU · 드라이버 | RTX 5060 Laptop 8GB · `nvidia-driver-620-open` 620.73.04 (`ubuntu-drivers`가 recommended로 고른 것) |
| 증상 | 부하를 걸면 소비전력이 **49.8~50.4W에 고정**, `clocks_throttle_reasons.active = 0x4`(SW Power Cap), SM 클럭 1400~1760MHz로 흔들림 |

## 0. 먼저 해야 하는 것 — 드라이버와 Secure Boot

GPU가 아예 안 보이면 이 단계부터다.

1. 드라이버 설치 (재부팅 전까지는 로드되지 않는다):

   ```bash
   ubuntu-drivers devices                       # recommended 확인 (여기서는 nvidia-driver-620-open)
   sudo apt-get install -y nvidia-driver-620-open
   ```

2. **Secure Boot가 켜져 있으면 모듈이 로드되지 않는다.** `sudo modprobe nvidia` →
   `Key was rejected by service`. 해결은 둘 중 하나:
   - BIOS에서 Secure Boot **Disabled** (가장 간단. 이번에 택한 방법). `sudo systemctl reboot --firmware-setup`으로 바로 BIOS에 들어갈 수 있다.
   - 서명 키(MOK) 등록: `sudo mokutil --import /var/lib/shim-signed/mok/MOK.der` → 재부팅 → 파란 MOK 화면에서 Enroll.
3. 확인: `mokutil --sb-state`, `nvidia-smi` (GPU 이름·드라이버 버전이 나오면 된다).

> 드라이버를 지우고 다시 설치(`apt purge '*nvidia*'` + `ubuntu-drivers autoinstall`)하는 것은 **이 문제의 해결책이 아니다.**
> 같은 패키지가 같은 상태로 다시 깔린다. 학습 중이면 GPU 드라이버가 사라져 학습이 죽는다.

## 1. 증상 확인 — 정말 50W에 걸려 있나

유휴 상태의 `nvidia-smi`는 한도를 정확히 보여 주지 않으므로 **부하를 걸고** 잰다.

```bash
cat > /tmp/gpuload.py <<'EOF'
import torch, time
x = torch.randn(8192, 8192, device="cuda", dtype=torch.float16)
t = time.time()
while time.time() - t < 22:
    for _ in range(20):
        y = x @ x
    torch.cuda.synchronize()
EOF
python /tmp/gpuload.py &
sleep 8
nvidia-smi --query-gpu=power.draw,clocks.sm,temperature.gpu,clocks_throttle_reasons.active --format=csv,noheader
nvidia-smi -q -d POWER | grep -E "Current Power Limit|Max Power Limit"
```

고쳐지기 전 결과: `power.draw ≈ 50W` · `0x...04`(SW Power Cap) · `Current Power Limit: 50.00 W` · `Max Power Limit: 115.00 W`.
**115W는 하드웨어가 허용하는 최대치일 뿐**이고, 한도를 올려 주는 쪽(아래 `nvidia-powerd`)이 없으면 기본 50W에 머문다.

## 2. 해 봤지만 소용없었던 것

| 시도 | 결과 |
|---|---|
| `sudo nvidia-smi -pl 115` | `Changing power management limit is not supported for GPU` — 노트북 GPU는 드라이버로 한도를 못 바꾼다 |
| `/sys/firmware/acpi/platform_profile`을 `max-power`로 | 프로파일은 바뀌지만 GPU 한도는 그대로 50W (재부팅하면 `performance`로 복귀) |
| Lenovo WMI 속성 (`/sys/class/firmware-attributes/lenovo-wmi-other-0/attributes/`) | `ppt_pl1_spl`, `ppt_pl2_sppt` — **CPU** 전력 한도뿐이고 GPU 한도는 노출되지 않는다 |
| BIOS/`Fn+Q`에서 성능 모드 | GPU 한도에는 반영되지 않았다 (Windows용 Legion Space 같은 도구가 필요한 경우가 많다) |
| 드라이버 재설치 | 위 설명대로 의미 없음 |

## 3. 원인 — `nvidia-powerd`가 없다

노트북 GPU는 **기본 TGP(여기서는 50W)** 에 CPU 쪽 여유 전력을 얹어 주는 **Dynamic Boost**로 최대 115W까지 올라간다.
리눅스에서 이것을 맡는 것이 `nvidia-powerd` 데몬이다. Ubuntu의 `nvidia-utils-620` 패키지는

- 실행 파일 `/usr/bin/nvidia-powerd`는 설치하지만,
- **systemd 서비스는 등록하지 않고** (파일이 `/usr/share/doc/nvidia-kernel-common-620/nvidia-powerd.service`에 문서로만 있다),
- **D-Bus 정책 파일도 주지 않는다.**

그래서 `systemctl status nvidia-powerd` → `Unit nvidia-powerd.service could not be found.` 이고 데몬이 한 번도 돌지 않았다.
일반 사용자로 직접 실행하면 `Permission denied: "/var/log/nvtopps/"` 로 죽는다 (root 서비스여야 한다).

## 4. 해결 (두 파일 + 서비스 시작)

```bash
# 1) 서비스 등록 (패키지가 문서 폴더에 둔 파일을 그대로 쓴다)
sudo cp /usr/share/doc/nvidia-kernel-common-620/nvidia-powerd.service /etc/systemd/system/nvidia-powerd.service
sudo systemctl daemon-reload
sudo systemctl enable --now nvidia-powerd
journalctl -u nvidia-powerd -n 5 --no-pager
#   → "Error requesting D-Bus name ... not allowed to own the service "nvidia.powerd.server" due to security policy"
```

데몬이 D-Bus로 노트북 펌웨어(EC)와 대화하는데, **이름을 소유할 권한 정책이 없어서** 거절된다. 정책 파일을 만든다:

```bash
# 2) D-Bus 정책: root가 nvidia.powerd.server 이름을 소유하고, 누구나 호출할 수 있게
sudo tee /etc/dbus-1/system.d/nvidia-dbus.conf >/dev/null <<'EOF'
<!DOCTYPE busconfig PUBLIC "-//freedesktop//DTD D-BUS Bus Configuration 1.0//EN"
 "http://www.freedesktop.org/standards/dbus/1.0/busconfig.dtd">
<busconfig>
  <policy user="root">
    <allow own="nvidia.powerd.server"/>
  </policy>
  <policy context="default">
    <allow send_destination="nvidia.powerd.server"/>
  </policy>
</busconfig>
EOF
sudo systemctl reload dbus
sudo systemctl restart nvidia-powerd
journalctl -u nvidia-powerd -n 5 --no-pager      # → "DBus Connection is established"
```

D-Bus 연결이 잡히면 **재부팅 없이, 돌고 있는 GPU 작업을 멈추지 않고** 바로 한도가 올라간다.

## 5. 결과 (같은 학습 부하, `nvtop`으로도 확인)

| 항목 | 이전 | 이후 |
|---|---|---|
| `Current Power Limit` | 50.00 W | **115.00 W** |
| 학습 중 소비전력 | 49.5 W (캡) | **74~89 W** |
| SM 클럭 | 1400~1760 MHz (흔들림) | **2430~2670 MHz** (안정) |
| 스로틀 사유 | `0x4` SW Power Cap | 전력 캡 아님 (`0x400`은 유휴 표시) |
| 온도 | 45~50 °C | 57 °C 부근 (여유 있음) |

`nvtop`에서는 `POW 74 / 115 W`로 보인다 (`sudo apt install nvtop`).

## 6. 유지·되돌리기·주의

- 서비스는 `enable`이라 **재부팅해도 유지**되고, D-Bus 정책 파일도 영구적이다. 재부팅 후에도 `nvidia-smi -q -d POWER | grep "Current Power Limit"`로 한 번 확인한다.
- 되돌리기: `sudo systemctl disable --now nvidia-powerd && sudo rm /etc/systemd/system/nvidia-powerd.service /etc/dbus-1/system.d/nvidia-dbus.conf`
- **드라이버 버전이 바뀌면**(예: 620 → 다른 버전) 서비스 파일 경로의 `620` 부분만 새 버전으로 바꿔 같은 방법으로 등록한다.
- 노트북이라 **장시간 부하에서는 열 때문에 한도가 내려갈 수 있다.** 긴 학습 중에는 `nvtop`/`nvidia-smi dmon`으로 온도와 전력을 가끔 본다.
- `nvidia-powerd`가 안 맞는 기기(Dynamic Boost를 지원하지 않는 GPU·펌웨어)에서는 D-Bus 연결 후에도 한도가 안 오를 수 있다.
  그때는 제조사 도구(Windows)나 BIOS 설정이 필요하다.
- 같은 방법을 다른 Ubuntu 노트북(NVIDIA dGPU)에도 쓸 수 있다. 증상 확인 → `systemctl status nvidia-powerd` 로 서비스 유무부터 본다.

## 관련 문서

- [../ai/ai-passwordless-robot-access.md](../ai/ai-passwordless-robot-access.md) — AI(Claude Code)가 서버를 비밀번호 없이 다루게 하는 SSH 키·sudo 설정 (이 서버를 원격으로 세팅할 때 같이 썼다)
- [../onnxruntime/](../onnxruntime/) — ONNX Runtime GPU/CPU 설치·CUDA provider
