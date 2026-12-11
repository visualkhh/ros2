# 네트워크 — 장비 · 주소 · 포트

목표: 로봇(pak) · GPU 서버(pa200) · 개발 PC 가 같은 무선망에서 서로 이름으로 찾고, 필요한 포트로만 붙는다.

```text
                 브라우저
                    │ HTTP + WebSocket :8080
 개발 PC ── srf_recycling_ws_viz_web ── SRF TCP :9000 ──┐
   │  (data-maker 도 :9000 으로)                         │
   │  cloude_ai_server :8769 ◀── (집기 방식 cloude-ai)── pak (로봇 엔진 srf_recycling_ws_real :9000, UDP 9099 알림)
   │                                                     │  검출 POST :8768 /detect/<모델>
 pa200 ── detect_server :8768 ◀──────────────────────────┤
       └─ vla_server    :8766 ◀── VLA POST /act/<run>/<step> ┘
```

## 포트 (코드 근거)

| 포트 | 누가 연다 | 누가 붙나 | 근거 |
|---|---|---|---|
| TCP **9000** | 로봇 엔진 · 시뮬레이터 (SRF 서버) | 웹 Viz 게이트웨이 · data-maker | `engine/run.cpp` (`--port`, `SRF_RECYCLING_WS_SERVER_PORT`) · `simulator/main.cpp` |
| UDP **9099** | 로봇 엔진이 1 초마다 브로드캐스트 (이름·포트) | `srf discover` · `--robot auto` | `../srf/engine/include/srf/net/net_peer.hpp` (`discovery_port`) · 끄기 `--no-announce` |
| TCP **8080** | 웹 Viz 게이트웨이 (`0.0.0.0`) — HTTP 와 WebSocket `/ws` 같은 포트 | 브라우저 | `run-viz-web.sh` · `../srf/viz/web/include/srf/viz_web/viz_web.hpp` |
| TCP **8768** | 검출기 서버 `tools/detect_server.py` (`0.0.0.0`) | 로봇 엔진 `object_detector` 노드 · 시뮬레이터 | `tools/run-detect.sh` · `engine/engine.hpp` (`detect_url`) |
| TCP **8766** | VLA 서버 `tools/vla_server.py` (`0.0.0.0`) | 로봇 엔진 `vla_pilot` 노드 | `tools/run-vla.sh` · 정책 `pick.vla.url` |
| TCP **8769** | AI API 게이트웨이 `tools/cloude/cloude_ai_server.py` (PC) | 로봇 엔진 (집기 방식 cloude-ai) | `tools/run-cloude.sh` · 정책 `pick.planner.url` |
| TCP **7860** | 라벨러 (`127.0.0.1` — 이 컴퓨터에서만) | 브라우저 | `data-maker/labeler/labeler.py` |

AI 서버가 붙는 주소는 `SRF_RECYCLING_WS_AI_BIND`(기본 `0.0.0.0`) 로 바꾼다.
같은 SRF 토큰을 쓰려면 엔진 `--token`(또는 `SRF_RECYCLING_WS_TOKEN`)과 게이트웨이 `--token` 을 맞춘다 (비우면 인증 없음).

## 주소 · 이름 (코드에 박힌 기본값)

| 어디 | 기본값 | 바꾸는 곳 |
|---|---|---|
| 웹 Viz → 로봇 | `pak.local:9000` | `SRF_RECYCLING_WS_VIZ_HOST` · `SRF_RECYCLING_WS_VIZ_PORT` (`run-viz-web.sh`) |
| data-maker → 로봇 | `pak.local:9000` | `ROBOT` (`data-maker/maker/run-maker.sh`) |
| 로봇 → 검출기 | `http://pa200.local:8768/detect` | `SRF_RECYCLING_WS_DETECT_URL` (`tools/cross/deploy-pi.sh` 가 만든 `run.sh`). 엔진 코드 기본은 `http://127.0.0.1:8768/detect` |
| 로봇 → VLA | `http://pa200.local:8766/act` | 정책 `pick.vla.url` (`artifacts/configs/policy/mission/default.yaml`, `vla-local.yaml` 은 `127.0.0.1:8766`) |
| 로봇 → AI API 게이트웨이 | `http://10.42.0.31:8769/opencode-go/vla` | 정책 `pick.planner.url` (`default.yaml` · `engine/nodes/mission/mission_policy.hpp`) |
| PC → pak (ssh · rsync) | ssh 이름 `pak`, 자리 `/home/pak/srf-robot` | `PI_HOST` · `PI_ROOT` (`tools/cross/*.sh`) |

- `pak.local` · `pa200.local` 은 mDNS(avahi)나 `/etc/hosts` 로 풀려야 한다. **pak 에서 `pa200.local` 이 풀려야** 검출·VLA 가 된다.
- `10.42.0.31` 은 개발 PC 의 주소를 **IP 로 박아 둔 것**이다 (DHCP 라 바뀔 수 있다). 바뀌면 정책 파일의 `pick.planner.url` 을 고친다.
- 웹 Viz 와 라벨러 브라우저는 AI 서버에 직접 붙지 않는다. 서버 상태는 로봇 노드가 재서 토픽으로 알린다.

## 무선 구성 (장비 쪽 설정 — 이 저장소 코드 밖)

아래는 장비에 해 둔 설정이라 저장소 코드로는 확인할 수 없다. 코드에 남은 흔적은 `10.42.0.31`(pa200 핫스팟 대역의 PC 주소) 하나다.

목표: pak 무선이 끊기지 않게 한다. 공유기(PA_Group1)에서는 pak 손실이 커서(viz 가 몇 초마다 끊김), **pa200 이 유선으로 인터넷을 받고 무선 카드로 AP(핫스팟)를 띄운다.** pak 과 개발 PC 는 이 AP 에 붙는다.

```text
 인터넷 ─ 유선 ─ pa200 (enp129s0)
                   │ NetworkManager "Hotspot" (wlp128s20f3 = 10.42.0.1, NAT · DHCP · DNS)
                   │ SSID pa200 · 2.4 GHz
          ┌────────┴────────┐
        pak (wlan0)      개발 PC
        10.42.0.203      10.42.0.31     (둘 다 DHCP)
```

| 장비 | 주소 | 이름 | 무선 MAC |
|---|---|---|---|
| pa200 (AP · 검출기 · VLA) | 10.42.0.1 (게이트웨이) | pa200.local | `08:eb:21:05:c8:5a` |
| pak (로봇) | 10.42.0.203 (DHCP) | pak.local | `2c:cf:67:47:1e:a1` (유선 eth0 `2c:cf:67:47:1e:a0`, 평소 안 꽂음) |
| 개발 PC | 10.42.0.31 (DHCP) | | `ec:ed:04:4d:e0:13` |

- 이 AP 에서는 mDNS 가 넘어가 `.local` 이름이 바로 풀린다 (`/etc/hosts` 에 적지 않는다). pak 의 `/etc/hosts` 는 cloud-init 이 부팅마다 다시 쓰므로, 고칠 때는 `/etc/cloud/templates/hosts.debian.tmpl` 도 같이 고친다.
- pak 무선 설정: `/etc/netplan/50-cloud-init.yaml`. netplan 에 AP 순위 키가 없어서 `/usr/local/sbin/wifi-priority.sh` 가 wpa_supplicant 직전에 순위를 넣는다 (pa200 > PA_Group1 > KANT_15F).
  순위는 **붙을 AP 를 고를 때만** 쓰인다 → pa200 AP 가 잠깐 꺼지면 pak 은 다른 AP 로 넘어가고 **스스로 돌아오지 않는다.** 그때는 pak 을 다시 켠다.
- 처음 IP 로 ssh 하면 `Host key verification failed` → `ssh -o StrictHostKeyChecking=accept-new pa200@10.42.0.1` 로 한 번 받는다.

AP 에 붙은 기기 보기 (pa200 에서):

```bash
sudo cat /var/lib/NetworkManager/dnsmasq-wlp128s20f3.leases   # 받아간 IP · MAC · 이름 (끊긴 기기도 남는다)
ip neigh show dev wlp128s20f3                                  # 지금 답하는 기기
nmcli -t -f NAME,DEVICE con show --active                      # Hotspot 이 떠 있나
```
