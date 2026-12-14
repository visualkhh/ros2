# 장비 IP 찾기 — pak · pa200

> **2026-12-09~ pa200 핫스팟 (SSID pa200, 10.42.0.0/24) 을 쓴다** — `.local` 이 mDNS 로 풀려 hosts 가 필요 없다.
> 붙은 기기 목록 · pak 이 안 보일 때는 [network.md 의 "지금 구성"](https://github.com/dooboostore-robotics/srf-examples/blob/main/recycling-ws/documents/network.md#wireless-setup-machine-side-configuration--outside-this-repos-code).
> 아래는 PA_Group1 (192.168.10.0/24) 때 방법 — 대역만 `10.42.0` 으로 바꾸면 그대로 쓴다.

`pak.local` · `pa200.local` 로 안 붙을 때 IP 를 찾는 명령. 주소 · MAC 표와 Wi-Fi 설정은
[srf-examples/recycling-ws/documents/network.md](https://github.com/dooboostore-robotics/srf-examples/blob/main/recycling-ws/documents/network.md).

| 장비 | 평소 IP (PA_Group1) | MAC |
|---|---|---|
| pak (Pi, 로봇) | 192.168.10.6 | 무선 `2c:cf:67:47:1e:a1` · 유선 `2c:cf:67:47:1e:a0` |
| pa200 (GPU 서버) | 192.168.10.7 | 무선 `08:eb:21:05:c8:5a` · 유선 `e8:97:44:cf:a3:70` |

PA_Group1 공유기는 mDNS(멀티캐스트) 를 넘기지 않아 `.local` 이름은 각 장비의 `/etc/hosts` 로 푼다.
그래서 **IP 가 바뀌면 이름으로도 안 붙는다** — 아래로 새 IP 를 찾고 `/etc/hosts` 를 고친다.

## 1. 이름이 가리키는 IP 와 살아 있는지

```bash
getent hosts pak.local                 # /etc/hosts 가 가리키는 IP
ping -c 2 -W 1 192.168.10.6            # 답이 없으면: 꺼짐 · 부팅 중 · 다른 Wi-Fi · IP 바뀜
```
pak 은 켜고 **1~2 분** 지나야 Wi-Fi 에 붙는다 — 바로 안 보이면 조금 기다렸다 다시 한다.

## 2. 내 PC 대역 확인

```bash
ip -4 -br addr                         # 예: wlp128s20f3  UP  192.168.10.5/24  → 대역 192.168.10.0/24
iw dev wlp128s20f3 link | grep SSID    # 내 PC 가 붙은 Wi-Fi (PA_Group1 이어야 같은 망)
```

## 3. MAC 으로 IP 찾기 (nmap 없이)

대역 전체에 ping 을 한 번씩 보내 ARP 표를 채운 뒤, 장비 MAC 으로 찾는다.
```bash
for i in $(seq 2 254); do (ping -c 1 -W 1 192.168.10.$i >/dev/null 2>&1 &); done; sleep 3
ip neigh | grep -i "2c:cf:67:47:1e"     # pak  (a1 무선 · a0 유선)
ip neigh | grep -i "08:eb:21:05:c8:5a"  # pa200
```
- 줄이 나오면 맨 앞이 지금 IP 다. `INCOMPLETE` · `FAILED` 는 답이 없다는 뜻.
- 아무 줄도 없으면 그 장비가 이 공유기에 **붙어 있지 않다** (전원 · 다른 Wi-Fi 확인).

nmap 이 있으면 SSH 열린 기기를 한 번에:
```bash
nmap -p 22 --open 192.168.10.0/24      # sudo nmap -sn 192.168.10.0/24 은 MAC 까지 보여 준다
```

## 4. 찾은 IP 로 접속

```bash
ssh pak@pak.local                       # 평소
ssh -o HostKeyAlias=pak.local pak@192.168.10.23   # IP 로 붙을 때 (known_hosts 는 pak.local 이름으로 들어 있다)
```
IP 로 그냥 붙으면 `Host key verification failed` 가 난다 — 키는 같고 이름만 달라서다. `HostKeyAlias` 로 이름을 맞춘다.

## 5. IP 가 바뀌었으면 /etc/hosts 고치기

PC · pak · pa200 **세 곳 모두** 같은 줄을 둔다.
```bash
sudo sed -i 's/^.*pak\.local.*$/192.168.10.23 pak.local pak/' /etc/hosts
getent hosts pak.local
```
pak 은 cloud-init 이 부팅 때 `/etc/hosts` 를 다시 쓰므로 `/etc/cloud/templates/hosts.debian.tmpl` 도 같이 고친다.

## 6. 장비 안에서 자기 IP 보기 (모니터 · 키보드가 있을 때)

```bash
ip -4 -br addr                         # wlan0 의 IP
iw dev wlan0 link | grep SSID          # 붙은 Wi-Fi (PA_Group1 이어야 한다)
```
