# 네트워크 — 장비 · 주소 · 무선

| 장비 | 이름 | 무선 MAC | 유선 MAC | 주소 (2026-12-08, PA_Group1) |
|---|---|---|---|---|
| 로봇 Pi 4 | pak | `2c:cf:67:47:1e:a1` (wlan0) | `2c:cf:67:47:1e:a0` (eth0) | 192.168.10.6 |
| GPU PC (검출기 · VLA 학습 · 추론) | pa200 | `08:eb:21:05:c8:5a` (wlp128s20f3) | `e8:97:44:cf:a3:70` (enp129s0) | 192.168.10.7 |

- AP: **PA_Group1** (5 GHz, 192.168.10.0/24, 게이트웨이 192.168.10.1). 전에 쓰던 PA_Group3_5G (10.2.170.x) 는 뺐다
- 주소는 DHCP — 공유기에서 무선 MAC 으로 예약해 둔다 (예약 전엔 바뀔 수 있다)
- `.local` 이름은 이 AP 에서 mDNS 로 안 풀리므로 `/etc/hosts` 에 적어 둔다 (pak · pa200 · 개발 PC 모두):
  `192.168.10.6 pak.local pak`, `192.168.10.7 pa200.local pa200`.
  pak 의 /etc/hosts 는 cloud-init 이 부팅마다 다시 쓰므로 `/etc/cloud/templates/hosts.debian.tmpl` 에도 같은 줄을 넣었다
- 로봇 → 검출기: `SRF_RECYCLING_WS_DETECT_URL` 기본값 `http://pa200.local:8768/detect` (tools/cross/deploy-pi.sh)
- 로봇 → VLA: 정책 `pick.vla.url` 기본값 `http://pa200.local:8766/act` (ml/vla/serve_smolvla.py)

## 로봇 Pi (pak, Raspberry Pi 4)

| 인터페이스 | MAC | 비고 |
|---|---|---|
| eth0 (유선) | `2c:cf:67:47:1e:a0` | 평소 안 꽂음 |
| wlan0 (무선) | `2c:cf:67:47:1e:a1` | 공유기 DHCP 예약 (고정 IP) 은 이 MAC 으로 |

- 접속: `ssh pak@pak.local` (hosts) 또는 `ssh pak@192.168.10.6`
- 무선 설정: `/etc/netplan/50-cloud-init.yaml` (systemd-networkd + wpa_supplicant). AP 두 개: PA_Group1 (먼저), KANT_15F.
  PA_Group3_5G 때 파일은 `/etc/netplan/50-cloud-init.yaml.bak-group3`
- **AP 우선순위**: netplan 1.2 는 access-points 에 `priority` 키가 없어 (적으면 "unknown key") 모든 AP 가 같은 순위로
  만들어지고, wpa_supplicant 가 신호로 골라 KANT_15F 에 붙곤 했다. 그래서
  `/etc/systemd/system/netplan-wpa-wlan0.service.d/priority.conf` 가 wpa_supplicant 직전에
  `/usr/local/sbin/wifi-priority.sh` 를 돌려 `/run/netplan/wpa-wlan0.conf` 의 PA_Group1 에 `priority=10` 을 넣는다
  (PA_Group1 이 없으면 KANT_15F). AP 를 바꾸면 netplan 과 이 스크립트의 SSID 를 같이 고친다.
  확인: `sudo grep -A1 PA_Group1 /run/netplan/wpa-wlan0.conf` · `sudo wpa_cli -i wlan0 status`

## GPU PC (pa200)

| 인터페이스 | MAC | 비고 |
|---|---|---|
| enp129s0 (유선) | `e8:97:44:cf:a3:70` | |
| wlp128s20f3 (무선) | `08:eb:21:05:c8:5a` | 공유기 DHCP 예약은 이 MAC 으로 |

- 접속: `ssh pa200@pa200.local` (hosts) 또는 `ssh pa200@192.168.10.7`

## `.local` 이 안 되는 이유

PA_Group1 (그리고 전에 쓰던 PA_Group3_5G) AP 는 무선 기기끼리 멀티캐스트 (mDNS 224.0.0.251:5353) 를 넘기지 않는다.
2026-12-08 확인: 개발 PC 의 nss-mdns · avahi 와 pak 의 avahi 는 정상이고, pak 에 유니캐스트로 (192.168.10.6:5353) "pak.local?" 을
물으면 192.168.10.6 으로 답하지만 멀티캐스트로 물으면 답이 없다. 공유기에서 멀티캐스트 필터 · AP 격리를 끄면 hosts 없이 된다
