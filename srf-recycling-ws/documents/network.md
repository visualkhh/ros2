# 네트워크 — 장비 · 주소 · 무선

| 장비 | 이름 | 무선 MAC | 유선 MAC | 주소 (2026-12-08, PA_Group3_5G) |
|---|---|---|---|---|
| 로봇 Pi 4 | pak | `2c:cf:67:47:1e:a1` (wlan0) | `2c:cf:67:47:1e:a0` (eth0) | 10.2.170.74 |
| GPU PC (검출기 · VLA 학습) | pa200 | `08:eb:21:05:c8:5a` (wlp128s20f3) | `e8:97:44:cf:a3:70` (enp129s0) | 10.2.170.79 |

- 주소는 DHCP — 공유기에서 무선 MAC 으로 예약해 둔다
- `.local` 이름은 이 AP 에서 mDNS 로 안 풀리므로 `/etc/hosts` 에 적어 둔다 (pak · pa200 · 개발 PC 모두):
  `10.2.170.74 pak.local pak`, `10.2.170.79 pa200.local pa200`.
  pak 의 /etc/hosts 는 cloud-init 이 부팅마다 다시 쓰므로 `/etc/cloud/templates/hosts.debian.tmpl` 에도 같은 줄을 넣었다
- 로봇 → 검출기: `SRF_RECYCLING_WS_DETECT_URL` 기본값 `http://pa200.local:8768/detect` (tools/cross/deploy-pi.sh)

## 로봇 Pi (pak, Raspberry Pi 4)

| 인터페이스 | MAC | 비고 |
|---|---|---|
| eth0 (유선) | `2c:cf:67:47:1e:a0` | 평소 안 꽂음 |
| wlan0 (무선) | `2c:cf:67:47:1e:a1` | 공유기 DHCP 예약 (고정 IP) 은 이 MAC 으로 |

- 접속: `ssh pak@<IP>` (호스트 이름 pak). 2026-12-08 기준 PA_Group3_5G 에서 `10.2.170.74` (DHCP — 예약 전엔 바뀔 수 있다)
- 무선 설정: `/etc/netplan/50-cloud-init.yaml` (systemd-networkd + wpa_supplicant). AP 두 개: PA_Group3_5G, KANT_15F
- **AP 우선순위**: netplan 1.2 는 access-points 에 `priority` 키가 없어 (적으면 "unknown key") 모든 AP 가 같은 순위로
  만들어지고, wpa_supplicant 가 신호로 골라 KANT_15F 에 붙곤 했다. 그래서
  `/etc/systemd/system/netplan-wpa-wlan0.service.d/priority.conf` 가 wpa_supplicant 직전에
  `/usr/local/sbin/wifi-priority.sh` 를 돌려 `/run/netplan/wpa-wlan0.conf` 의 PA_Group3_5G 에 `priority=10` 을 넣는다
  (PA_Group3_5G 가 없으면 KANT_15F). 확인: `sudo grep -A1 PA_Group3_5G /run/netplan/wpa-wlan0.conf`
- **`pak.local` 이 안 된다 (PA_Group3_5G)**: 이 AP 는 무선 기기끼리 멀티캐스트 (mDNS 224.0.0.251:5353) 를 넘기지 않는다.
  pak 의 avahi 는 정상 (유니캐스트로 10.2.170.74:5353 에 물으면 답한다). IP 로 쓰거나 AP 에서 mDNS · 멀티캐스트를 허용한다
