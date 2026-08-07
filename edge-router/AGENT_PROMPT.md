# 에이전트 과제: 엣지라우터 데몬 (RPi Zero + ME25LS02 앵커)

너는 Raspberry Pi Zero (W/2W, Raspberry Pi OS)에서 돌아갈 **엣지라우터 데몬**을
작성한다. Pi에는 nRF54L15+SX1262 콤보 보드(ME25LS02, 노드ID "P10")가 USB로
연결되어 있고, 이 보드는 이미 다음을 수행 중이다:

- BLE Channel Sounding **initiator(앵커)**: 주변 reflector 노드와 거리 측정
- Bluetooth Mesh 노드: 그룹 0xC000에 15초 주기 하트비트(MHB) 송수신
- LoRa 922MHz: 페이저 메시 텔레메트리 송수신 (CS 거리를 10초 주기 방송 포함)

보드 펌웨어는 **수정하지 않는다**. 인터페이스는 USB-UART 콘솔(115200 8N1)
하나이며, 콘솔에 흐르는 로그를 파싱해 구조화하는 것이 이 데몬의 핵심이다.

## 시리얼 포트 — 반드시 지킬 것 (실기에서 검증된 함정들)

1. **포트는 데몬 시작 시 한 번만 열고 계속 유지한다.** 보드의 CH343 브리지는
   DTR/RTS가 리셋에 물려 있어, 포트를 열 때마다 보드가 재부팅될 수 있다.
   명령마다 여닫는 구조는 금지.
2. **exclusive open**: 다른 프로세스가 잡고 있으면 조용히 실패한다. flock 등으로
   단일 소유를 보장하라.
3. **보드로 보내는 명령은 슬로우피드**: 한 글자당 20ms 간격으로 전송. 보드의
   UART RX가 8바이트 이상 버스트를 흘린다.
4. **USB가 불시에 끊길 수 있다** (커넥터 접촉 이슈). ENXIO/ENODEV를 감지하면
   백오프 재시도로 재연결하고, 재연결 = 보드 리부팅일 수 있음을 상태에 반영하라.
5. 수신 스트림에는 **ANSI 컬러 코드**(`\x1b[...m`)와 셸 프롬프트(`pager:~$`)가
   섞여 있다. 파싱 전에 스트립하라. 부팅 직후엔 바이너리 노이즈도 온다.

## 파싱할 콘솔 라인 (실제 포맷, `I:`/`W:`/`E:` 로그 프리픽스)

| 이벤트 | 예시 |
| --- | --- |
| CS 거리 (자체 측정, 초당 수 회) | `I: distance: ifft 0.81 m, phase_slope 0.79 m, rtt 11.52 m` |
| LoRa 수신 메시지 | `I: message [-52 dBm / 11 dB]: CS ifft=0.82m ps=0.83m rtt=11.33m` |
| LoRa 이웃 발견/갱신 | `I: new neighbour "P11" (reported rssi -41 dBm)` / `I: <<< beacon from "맛밤"` |
| 자기 HB 송신 (cs= 필드 포함 가능) | `I: >>> HB	P10	rssi=-51	cs=0.81` (탭 구분) |
| Mesh 하트비트 수신 | `I: <<< mesh MHB "P11" from 0x0011 (ttl 7, rssi -43)` |
| Mesh 하트비트 송신 | `I: >>> mesh MHB "P10" -> 0xC000` |
| BLE 연결/해제 | `I: connected to E1:F1:...(random) (err 0x00)` / `I: disconnected (reason 0x08)` |
| TX 장애 (펌웨어가 자가복구/리부팅함) | `E: transmit failed (err -11): ...` / `radio wedged ... rebooting` |
| 부팅 배너 (리부팅 감지용) | `*** Booting nRF Connect SDK ...` |

보드에 보낼 수 있는 셸 명령: `pager status`, `pager nbr`, `pager rssi`,
`pager cs`, `pager send <text>`, `pager beacon`. 응답도 위 스트림에 섞여
돌아온다 (요청-응답 매칭은 타임아웃 기반 best-effort로 충분).

## 데몬 요구사항

- **Python 3.9+, 의존성 최소화**: pyserial 필수. MQTT는 paho-mqtt를 쓰되
  설정으로 끌 수 있게 (없으면 로컬 기록만).
- 구조: 시리얼 리더 스레드 → 라인 파서 → 이벤트 버스 → 싱크들.
- **이벤트는 JSON Lines로 로컬에 기록** (`/var/log/edge-router/events.jsonl`,
  로테이션). 각 이벤트: `ts`(ISO8601), `type`, 파싱된 필드, `raw`.
- **상태 집계** (메모리): 앵커 자신의 상태(마지막 부팅, CS 연결 여부),
  피어별 최신 CS 거리(이동평균 옵션), LoRa 이웃 테이블(마지막 수신 시각·rssi),
  Mesh 피어(주소·마지막 MHB·rssi). 
- **MQTT 퍼블리시** (설정 시): `edge/<anchor_id>/cs/<peer>` 에 거리,
  `edge/<anchor_id>/mesh/<addr>` 에 MHB, `edge/<anchor_id>/status` 에 자체 상태.
  retain은 status만.
- **HTTP 상태 엔드포인트**: stdlib http.server 로 `GET /status` → 집계 상태
  JSON. 포트 8080. (대시보드는 범위 외.)
- **명령 프록시**: `POST /send {"text": "..."}` → `pager send ...` 슬로우피드
  전송. (관제에서 방송 메시지 보내는 용도.)
- **systemd 유닛 파일** 포함 (`edge-router.service`, Restart=always).
- 설정은 단일 TOML/INI (`/etc/edge-router.conf`): 시리얼 포트 경로, anchor_id,
  MQTT 브로커, 로그 경로.
- **테스트**: 파서는 순수 함수로 분리하고, 위 표의 예시 라인들 + ANSI 오염
  버전을 픽스처로 한 단위테스트를 작성하라. 시리얼 없이 `--replay <file>`로
  기록된 로그를 재생하는 모드도 넣어라 (개발·CI용).
  **`fixtures/` 디렉토리에 실기 캡처 원본 8종이 준비되어 있다** — 목록과
  내용은 `fixtures/README.md` 참고. 단위테스트와 replay 검증은 이 파일들을
  기준으로 하라 (합성 예시 문자열만으로 통과시키지 말 것).

## 범위 밖 (하지 말 것)

- 펌웨어 수정, 삼변측량/파티클 필터(다음 단계), 웹 UI, 인증.

## 완료 기준

`--replay` 로 픽스처 로그를 먹이면 JSONL 이벤트와 `/status` 집계가 정확히
나오고, 실기에서는 데몬 시작 → 보드 리부팅 1회(포트 오픈) → 이후 이벤트가
끊김 없이 흐르며, USB를 뽑았다 꽂아도 스스로 복구한다.
