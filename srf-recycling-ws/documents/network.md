# 네트워크 — 장비 · 주소 · 무선

## 지금 구성 (2026-12-09~): pa200 핫스팟

PA_Group1 공유기에서 pak 무선 손실이 컸다 (ping 4~12 %, TCP 재전송 ~35 %, viz 가 7 s 마다 끊김).
그래서 **pa200 이 유선으로 인터넷을 받고, 무선 카드로 AP (핫스팟) 를 띄운다.** pak 과 개발 PC 는 이 AP 에 붙는다.
바꾼 뒤 pak → pa200 ping 손실 0 % (40/40, 1400 B 30/30).

```
 인터넷 ─ 유선 ─ pa200 (enp129s0, DHCP)
                   │ NetworkManager "Hotspot" (wlp128s20f3 = 10.42.0.1, NAT · DHCP · DNS)
                   │ SSID pa200 · 2.4 GHz ch 1 · WPA2/WPA3 (비밀번호는 pa200 의 Hotspot 설정 · pak netplan)
          ┌────────┴────────┐
        pak (wlan0)      개발 PC (wlp128s20f3)
        10.42.0.203      10.42.0.31
```

| 장비 | 이 AP 에서 주소 | 이름 |
|---|---|---|
| pa200 (AP · 검출기 8768 · VLA 8766) | 10.42.0.1 (고정, 게이트웨이) | pa200.local |
| pak (로봇) | 10.42.0.203 (DHCP — 바뀔 수 있다) | pak.local |
| 개발 PC (viz-web) | 10.42.0.31 (DHCP) | |

- **이름**: 이 AP 는 mDNS 를 넘긴다 — `/etc/hosts` 에 적지 않고 `.local` 로 붙는다 (avahi).
  PA_Group1 때 적은 `192.168.10.6/7` 줄은 개발 PC · pa200 · pak (`/etc/hosts` 와 cloud-init 템플릿
  `/etc/cloud/templates/hosts.debian.tmpl` 둘 다) 에서 주석 처리했다. pak 은 템플릿까지 고쳐야 한다 — 부팅마다 hosts 를 다시 쓴다.
- **pak 의 AP 순위** (`/usr/local/sbin/wifi-priority.sh`): pa200 20 > PA_Group1 10 > KANT_15F 0.
  순위는 *연결할 AP 를 고를 때만* 쓰인다 — pa200 AP 가 잠깐 꺼지면 (pa200 재부팅 · 핫스팟 재시작 · 랜선 다시 꽂기)
  pak 은 PA_Group1 로 넘어가고, pa200 이 살아나도 **스스로 돌아오지 않는다.** 그러면 개발 PC (pa200 AP) 에서 pak 이 안 보인다
  → pak 을 껐다 켠다 (부팅 때 pa200 을 먼저 고른다).
- 개발 PC 에서 viz: `./run-viz-web.sh` 는 `pak.local:9000` 에 붙는다.
- 처음 IP 로 ssh 하면 `Host key verification failed` — `ssh -o StrictHostKeyChecking=accept-new pa200@10.42.0.1` 로 한 번 받는다.

### AP 에 붙은 기기 보기 (pa200 에서)

```bash
sudo cat /var/lib/NetworkManager/dnsmasq-wlp128s20f3.leases   # 받아간 IP · MAC · 이름 (끊긴 기기도 lease 가 남는다)
ip neigh show dev wlp128s20f3                                  # 지금 답하는 기기 (REACHABLE · STALE)
nmcli -t -f NAME,DEVICE con show --active                      # Hotspot 이 wlp128s20f3 에 떠 있나
sudo apt install iw && iw dev wlp128s20f3 station dump         # 붙은 기기마다 신호 · 속도 · 붙은 시간 (iw 는 기본 설치 안 됨)
```
- lease 줄: `만료시각 MAC IP 이름 client-id` — pak 은 `2c:cf:67:47:1e:a1`, 개발 PC 는 `ec:ed:04:4d:e0:13`.
- lease 에 있는데 `ip neigh` 에 없거나 `FAILED` 면 지금은 안 붙어 있다 (위의 "스스로 돌아오지 않는다").

### PA_Group1 로 되돌리기

pa200: 핫스팟 끄기 (`nmcli con down Hotspot`) → 무선을 PA_Group1 에 다시 붙인다. pak 은 pa200 AP 가 없으면 PA_Group1 로 붙는다.
개발 PC · pa200 · pak (템플릿 포함) 의 `/etc/hosts` 주석을 푼다. pak netplan 원본: `/etc/netplan/50-cloud-init.yaml.bak-before-pa200`.

## PA_Group1 (2026-12-08 까지)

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
- 무선 설정: `/etc/netplan/50-cloud-init.yaml` (systemd-networkd + wpa_supplicant). AP 세 개: pa200 (2026-12-09~, 먼저), PA_Group1, KANT_15F.
  PA_Group3_5G 때 파일은 `/etc/netplan/50-cloud-init.yaml.bak-group3`
- **AP 우선순위**: netplan 1.2 는 access-points 에 `priority` 키가 없어 (적으면 "unknown key") 모든 AP 가 같은 순위로
  만들어지고, wpa_supplicant 가 신호로 골라 KANT_15F 에 붙곤 했다. 그래서
  `/etc/systemd/system/netplan-wpa-wlan0.service.d/priority.conf` 가 wpa_supplicant 직전에
  `/usr/local/sbin/wifi-priority.sh` 를 돌려 `/run/netplan/wpa-wlan0.conf` 에 pa200 `priority=20` · PA_Group1 `priority=10` 을 넣는다
  (둘 다 없으면 KANT_15F). AP 를 바꾸면 netplan 과 이 스크립트의 SSID 를 같이 고친다.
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
