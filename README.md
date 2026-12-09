# ME25LS02 — LoRa 페이저 + BLE Channel Sounding

Minew **ME25LS02** (nRF54L15 + LLCC68) 용 Zephyr / nRF Connect SDK 펌웨어.

두 무선의 약점이 정확히 반대라서 한 모듈에 얹는 의미가 있다.

- **LoRa**는 km 단위로 닿지만, 거리는 RSSI로 짐작할 수밖에 없고 멀티패스 때문에
  그 값은 거리 지표로 거의 못 쓴다.
- **Channel Sounding**은 1 m 이하로 거리를 재지만 BLE 도달 범위 안에서만 된다.

그래서 이 펌웨어는 둘을 붙인다. Initiator 빌드는 CS로 잰 거리를 **LoRa 비컨에
실어 보낸다** (`HB\t<id>\trssi=<v>\tcs=<m>`). 메시 전체가 "저 두 노드는 지금
3.2 m 떨어져 있다"를 알게 된다.

베이스는 두 가지다.

- **pager-lora-seeeed** — LoRa 메시징 프로토콜 전체. 온에어 포맷을 바이트 단위로
  그대로 유지해서 기존 페이저 / T-Deck / Heltec 릴레이 노드와 그대로 통신된다.
- **nRF Connect SDK `channel_sounding/ras_{initiator,reflector}`** 샘플 — 측정
  경로(서브이벤트 수집, 스텝 파싱, 거리 엔진, 미디언 필터)는 검증된 코드라
  그대로 가져왔고, 그 주변 오케스트레이션만 다시 짰다.

---

## 상태

**LoRa 링크 실기 개통 완료 (2026-08-06).** 실물 ME25LS02(1N62TD-5)에서
lora-only 빌드로 기존 페이저 플릿("맛밤", DX-LR02 노드)과 922 MHz 양방향
송수신 검증 — 수신 -74 dBm / SNR 12 dB, 송신 메시지 페이저 화면 표시 확인.
브링업에서 잡은 실기 이슈 세 가지, 전부 수정 반영됨:

1. **SPI MOSI/MISO 스왑** — 데이터시트 6페이지 표가 맞고 회로도가 틀렸다
   (HARDWARE.md SPI_SWAP 참고). `pager radioreg`로 2분 판정.
2. **TX 개행 종결자** — 페이저 플릿은 페이로드를 '\n'으로 끝나는 텍스트
   라인으로 파싱한다. 없으면 칩은 수신해도 파서가 라인을 영영 못 닫는다
   (`lora_link.c emit_raw` 주석 참고).
3. **neighbor id 트림** — 페이저 비컨의 트레일링 개행이 id를 오염시키던 것.

**Channel Sounding 실측도 완료 (2026-08-06).** ME25LS02 두 대(P10 initiator /
P11 reflector)로 BLE 연결 → 페어링 → CS 측정 → 거리 산출까지 전 파이프라인
검증: 책상 위 ~1 m 거리에서 `ifft 1.17 m` (안정), `phase_slope ~1.7 m`,
`rtt ~12 m`(원래 거침). 측정된 거리는 LoRa 비컨(`cs=1.17`)과 30초 주기
리포트 라인으로 페이저 메시에 실시간 중계된다.

브링업에서 추가로 잡은 것 두 가지:

4. **BLE 연결 실패 시 커널 패닉** — connected/disconnected 콜백의 잘못된
   `bt_conn_unref()` (refcount 언더플로우 → host/conn.c 어설션). 수정됨.
5. **ME25LE02 캐리어에서 LFXO 사용 불가** — 캐리어가 XL1/XL2(P1.00/P1.01)를
   핀헤더로 뽑아놔 32.768 kHz 크리스털이 정상 발진하지 못한다. 커널 시간이
   71배 느려져 BLE 타이밍 전체가 무너졌었다 (HARDWARE.md LFXO_DEAD_ON_CARRIER
   참고). CS 빌드는 `K32SRC_RC`(보정 내부 RC)로 운용; 커스텀 보드에서 LFXO 복귀.

| 빌드 | FLASH | RAM |
| --- | --- | --- |
| lora-only | 114 KB (7.3%) | 29 KB (11.2%) |
| reflector | 318 KB (20.4%) | 75 KB (28.7%) |
| initiator | 356 KB (22.8%) | 93 KB (35.8%) |
| reflector + BT Mesh relay | 400 KB (26.2%) | **89 KB (34.0%)** |

마지막 줄이 TRL 과제의 마스크 노드 구성(CS reflector + Mesh relay + LoRa)의
실측 버짓이다 — Mesh 스택이 +14 KB에 그쳐 256 KB SoC에서 여유가 크다.
`app/mesh-test.conf` + `CONFIG_APP_MESH_STUB` 조합으로 재현:

```bash
west build ... -- "-DEXTRA_CONF_FILE=reflector.conf;mesh-test.conf"
```

브링업할 때 순서는 [먼저 확인할 것](#먼저-확인할-것) 참고.

---

## 폰 대시보드 (BLE_LINK.md Profile B) — 2026-10-08

네이티브 앱 **[v-mesh-coordinator](https://github.com/zobithecat/v-mesh-coordinator)**(iOS/Android)가
이 노드에도 붙는다. 전송층은 [BLE_6_lora_combo-seeeed](../BLE_6_lora_combo-seeeed)의
`ble_dash.c`를 그대로 가져왔고(Nordic UART Service, JSON 라인, **별도 Bluetooth identity**로
`PAGER-<id>` 광고), 프로토콜층 `dash.c`는 이 저장소의 구형 `lora_link` API에 맞춰 다시 썼다.
CS 링크와 폰 링크는 identity와 역할로 구분한다 — initiator 쪽은 central 링크만, reflector 쪽은
기본 identity의 peripheral 링크만 자기 것으로 본다 (`conn_is_mine`). `lora-only` 빌드엔 들어가지 않는다.

| 역할 | 추가된 BT 설정 |
| --- | --- |
| initiator | `BT_PERIPHERAL`, `BT_MAX_CONN=2`, `BT_ID_MAX=2`, `BT_EXT_ADV` |
| reflector | `BT_MAX_CONN=2`, `BT_ID_MAX=2`, `BT_EXT_ADV` |
| dual | `BT_MAX_CONN=3`, `BT_CTLR_SDC_PERIPHERAL_COUNT=2`(reflect 턴에 CS 피어 + 폰), `BT_ID_MAX=2` |
| mesh-test | 광고 세트 3 → 4 (대시보드 identity 몫) |

`hello.kind = "anchor"`로 앱이 이 노드를 알아보고 CS 카드를 그린다. 구형 `lora_link`는 봉투
정보를 콜백에 안 넘기므로 수신 채팅의 `from`은 `?`, RSSI/SNR은 링크의 마지막 값, 홉은 마지막 ttl에서
계산한 값이다. 노드 테이블은 HB 이웃만(`prssi` = 상대가 우리를 들은 세기).

| 명령 (폰 → 노드) | |
| --- | --- |
| `GET` `MSG <text>` `ID <name>` `BCN` | Profile B 그대로 (`BCN` = HB 즉시, `MSG`는 `[이름] ` 접두 후 송신) |
| **`CSCAL <true_m>` / `CSCAL clear`** | **CS 거리 보정.** 두 노드를 아는 거리(1 m)에 두고 방문이 2회 이상 끝난 뒤 보내면, 최근 120 s 동안 그 피어에게 잰 raw ifft의 중앙값 − 참값을 cm로 settings(ZMS)에 저장하고 이후 모든 ifft/phase-slope에서 뺀다(rtt는 그대로). `t:"cfg"`로 `cs_cal_cm`·`samples`·`peer` 응답. reflector는 재지 않으므로 `err` — 셸은 `pager cscal <m>|clear|show` |
| **`TIME <epoch_s>`** | 폰의 시계. `epoch − uptime`으로 기억해 `st.time`에 보이고 `!TM`(PROTOCOL v1.25)으로 600 s마다 + 설정 직후 1회 방송 (`src=P`). 호스트가 넣은 `N` 시계가 7200 s 안쪽이면 무시한다(v1.31) |
| **`NODEID <id>`** | 라우팅 id 저장 (`[A-Z][0-9A-F]{2}`, 재부팅 후 BLE 이름·메시 주소 반영) |
| **`RELAY 1` / `RELAY 0`** | **LoRa 릴레이 역할**(기본 꺼짐). 켜면 §4 문법을 통과한 새 프레임 중 ttl > 1인 것을 src·pktid 그대로 ttl − 1로 재전송 — 재전송마다 CAD(LBT, 비지속 백오프), 사전 대기 없음(§8), 내 `[SOF]`…`[EOF]` 중엔 대기(§5), 5 s 넘게 밀린 건 버림. settings(ZMS) 저장·즉시 적용. 응답 `t:"cfg"` `relay`, `hello.relay`, `st.relay`·`st.fwd`. 셸 `pager relay on\|off` |
| **`TTL <1-3>`** | 이 노드가 **내보내는** 프레임의 ttl 상한(기본 3, 저장·즉시 적용). `min(요청, 상한)` — HB와 더 낮은 응답 ttl은 그대로, 재전송은 언제나 받은 ttl − 1. 3이 상한: 받는 쪽이 ttl > 3을 손상으로 버린다(§4). 응답 `t:"cfg"` `ttl`, `hello.ttl`·`st.ttl`. 셸 `pager ttl n` |
| **`EVAC <id>` / `EVAC off`**, **`TAG on|off`** | 셸의 `pager evac` / `pager tag`와 같음 (`TAG on` = `CS tag`, `TAG off` = `CS dual`, 저장됨) |
| **RAW 특성** (`6e400004-…`, notify) | **CS 절차별 원자료 스트림** — 톤마다 로컬·리모트 I/Q와 양쪽 품질, RTT 합, 보드의 ifft/ps/rtt. 폰이 이 특성을 구독하는 동안만 기록·전송(절차당 ~1 KB, 순회 모드 ~2건/s). 조각 포맷·레코드 포맷·재조립 규칙은 `app/RAW_FORMAT.md`, PC 파서·재계산 검증은 `edge-router/csraw.py`. 구독 해제 시 큐 폐기. `CONFIG_APP_CS_RAW` |
| **`CS off|anchor|dual|tag`** | **이 노드의 CS 역할.** settings에 저장돼 재부팅 후에도 유지. `off` = CS 안 함(광고·스캔 없음, 블루투스·메시·폰 대시보드는 그대로 — 엣지 라우터 P10용), `anchor` = 재기만 받음 + `SYS CALIB <s>` 동안 다른 앵커를 돌며 서로 잼, `dual` = 번갈아(기본), `tag` = 재기만 함, 방 앵커 순회. 응답 `{"t":"cfg","csmode":"…","applied":"now"}`, hello/`st`에 `csmode`. 셸 `pager csmode <모드>`. dual 빌드만 바뀌고, 고정 역할 빌드는 자기 역할만 보고 |

`t:"cs"` 이벤트(방문 하나: `peer` `ifft` `ps` `rtt` **`raw`**, 그리고 `ifft_min` = 그 방문에서 돈 절차들의 최솟값 — 다중경로는 길게만 틀리므로 엣지 라우터가 바닥값도 받는다, 2026-11-05)는 폰이 켜져 있는 동안 CS 보정 화면의
재료가 된다. 보정값은 `pager cs`에도 `(raw … m, offset … cm)`로 찍힌다.

## 하드웨어

핀 매핑, 데이터시트가 자기모순인 지점, 크리스털 구성은 전부
**[HARDWARE.md](HARDWARE.md)** 에 근거와 함께 정리해뒀다. 요약만:

| | |
| --- | --- |
| MCU | nRF54L15 (Cortex-M33 128 MHz), 1.5 MB RRAM, 256 KB RAM |
| LoRa | LLCC68 (SX1262 호환), SPIM00, DIO1=P0.00 BUSY=P0.01 NRESET=P0.02 |
| RF 스위치 | FM8625H — VCTL은 LLCC68 DIO2, VDD는 P0.03 |
| 콘솔 | UART20, **P1.04 = TX / P1.05 = RX**, 115200 8N1 |
| 밴드 | KR920 / 922.0 MHz (품번 `-7`) |

**USB 없다.** nRF54L15에 USB 컨트롤러가 없어서 (데이터시트 3페이지 설명은 부정확)
콘솔은 UART, 플래싱은 SWD뿐이다.

---

## 빌드

**네이티브 빌드가 기본이다** (2026-08-06 전환). macOS arm64용 NCS 툴체인
(`/opt/nordic/ncs/toolchains/`)과 NCS v3.4.0 소스 트리(`~/ncs/v3.4.0`)를 쓰며,
Docker 에뮬레이션 대비 5~10배 빠르다 (풀빌드 ~1분).

```bash
./build-native.sh initiator
./build-native.sh reflector
./build-native.sh lora-only
```

결과물은 `build-<role>/app/zephyr/zephyr.hex`.

새 머신에서의 1회 셋업은 [build-native.sh](build-native.sh) 상단 주석 참고
(nrfutil + sdk-manager + toolchain install + NCS 소스).

> 이전의 Docker 빌드(`docker/` 스크립트)는 폴백으로 저장소에 남아 있지만,
> 이 맥의 볼륨(`ncs-v3.4.0`)과 툴체인 이미지는 삭제했다. 다시 쓰려면
> `./docker/setup.sh`부터. Apple Silicon에서는 에뮬레이션이라 느리고
> 빌드 후 컨테이너가 exit에서 hang하는 문제가 있다 (hex 생성 감지 후
> `docker kill`로 우회).

### 역할은 빌드 타임에 고정된다

Channel Sounding은 initiator 1대 + reflector 1대가 있어야 성립한다. 컨트롤러의
`BT_CTLR_SDC_CS_ROLE_*_ONLY` 옵션이 이미지 단위라서 역할을 런타임에 못 바꾼다.
**모듈 하나는 initiator로, 짝은 reflector로 구우면 된다.**

`CONFIG_APP_CS_PEER_NAME`(initiator 쪽)과 `CONFIG_BT_DEVICE_NAME`(reflector 쪽)이
서로 일치해야 스캔 필터에 걸린다. 기본값은 둘 다 `"ME25LS02 CS Reflector"`.

---

## 플래싱

SWD만 된다. 이 벤치의 표준 장비는 **RP2040-Zero + debugprobe 펌웨어**
(CMSIS-DAP): GP2→SWDCLK, GP3→SWDIO, GND→GND (베이스보드 뒷면 헤더).
배선은 반드시 무전원 상태에서, 전원은 같은 허브에서 (HARDWARE.md 참고).

```bash
probe-rs download --chip nRF54L15 --binary-format hex build-initiator/app/zephyr/zephyr.hex
probe-rs reset --chip nRF54L15
```

플래싱 직후 첫 부팅에서 콘솔이 침묵하면 리셋을 한 번 더 (probe-rs reset 또는
NRST 버튼) — 재현되는 버릇이다.

```bash
nrfjprog --program build-initiator/app/zephyr/zephyr.hex --sectorerase --verify --reset
```

---

## 콘솔

P1.04/P1.05에 USB-UART 어댑터를 물리고 115200 8N1.

```bash
screen /dev/tty.usbserial-XXXX 115200
```

셸 명령:

| 명령 | 하는 일 |
| --- | --- |
| `pager status` | 노드 id, 링크 상태, CS 상태, 업타임 |
| `pager send <text>` | LoRa로 메시지 전송 (큐잉 후 즉시 반환) |
| `pager nbr` | 비컨이 들린 이웃 목록 (id, age, 상대가 보고한 RSSI) |
| `pager rssi` | 마지막 수신 패킷의 RSSI/SNR + 해석 |
| `pager rf` | 컴파일된 PHY 파라미터와 페이로드별 ToA |
| `pager cs` | Channel Sounding 상태와 세 가지 거리 추정치 |
| `pager beacon` | 비컨 즉시 송신 |
| `pager time [<epoch_s> [G\|N\|P]]` | 벽시계 조회/설정 (PROTOCOL v1.31). 출처 기본 `N`, 설정 직후 `!TM` 1회. 인자 없으면 `epoch src age`, 없으면 `-`. 엣지 라우터 Pi가 NTP 동기 중일 때만 링크 연결·보드 부팅·매시간 넣는다. `G`/`N` 시계는 `!TM`을 300 s마다, `P`/`R`은 600 s마다 |
| `pager cfg node-id [<id>]` | 메시 노드 주소 조회/설정 (NVS 영속) |
| `pager cfg sender-id [<id>]` | 표시 이름 조회/설정 |

`node-id`는 릴레이 계층의 dedup 주소다. **두 노드가 같은 id를 쓰면 서로의
트래픽을 중복으로 보고 조용히 버린다.** 모듈마다 다르게 줘야 한다.

---

## 먼저 확인할 것

브링업 순서를 이 순서로 잡으면 문제를 좁히기 쉽다.

**1. `lora-only` 빌드부터.** Bluetooth를 아예 빼고 LoRa만 세운다. 부팅 로그에
`SF9 BW125000 CR4/6 ...` 줄이 뜨면 LLCC68 초기화까지 성공한 것이다.

**2. 라디오가 죽은 것 같으면 `pager radioreg`부터.** 드라이버 init은 write-only
라서 SPI가 완전히 죽어 있어도 부팅 로그는 멀쩡하고, TX에서만 err -11이 난다.
`pager radioreg`가 GetStatus=0x00을 돌려주면 칩이 버스에 없는 것이다. MOSI/MISO
매핑은 실기 판정 완료 — 데이터시트 6페이지 표(P2.02=MOSI, P2.04=MISO)가 맞고
9페이지 회로도가 틀렸다 (HARDWARE.md SPI_SWAP 참고). 현재 pinctrl이 그 값이다.

**3. 두 대를 3 m 이상 떼어놓고 테스트한다.** 책상 위 30 cm 거리에서 +22 dBm으로
쏘면 수신단이 포화돼서, 주차장 건너편보다 오히려 패킷 손실이 심하다.
`pager rssi`가 -30 dBm보다 크면 그 상황이다. `CONFIG_APP_LORA_TX_POWER`를
낮추거나 거리를 벌린다.

**4. 그 다음 initiator/reflector 쌍을 올린다.** reflector가 광고를 시작하면
initiator 로그에 `reflector found:` → `MTU exchange success` →
`CS config 0 created` → `distance: ifft ... m` 순으로 찍힌다.

---

## 이식된 것 / 안 된 것

pager-lora-seeeed는 ESP32/Arduino 코드라 Zephyr로는 전면 재작성이다. 이번
범위는 **코어**로 잡았다.

**이식됨**

- LoRa 메시징 전체 — `[SOF]` / 청크 / `[EOF]` 프레이밍, UTF-8 경계 분할,
  `\n` ↔ `[NL]` 치환, 프레임 재조립과 EOF 타임아웃 복구
- 릴레이 계층 — `R|src|pktid|ttl|line` 엔벨로프, dedup 링, 자기 에코 제거
- 비컨/이웃 테이블, 링크 up/down 워치독
- Range 테스트 PING/PONG (릴레이 충돌 회피용 지연 응답 포함)
- ToA 계산과 그로부터 유도되는 패킷 간 페이싱
- 시리얼 디버그 메뉴 → Zephyr 셸

**안 됨 (별도 과제)**

- BLE HID 키보드 호스트
- 두벌식 한글 IME
- SSD1306 OLED 디스플레이와 한글 폰트

이 셋은 모듈에 디스플레이도 키보드도 안 붙어 있는 현재 상태에서는 검증할 방법이
없어서 뺐다. 필요해지면 `lora_link_send()` / `lora_link_set_callbacks()` 위에
얹으면 되도록 API는 열어뒀다.

---

## 알아둘 제약

**TX CRC를 끌 수 없다.** Zephyr의 LoRa 드라이버는 `RadioSetTxConfig(...)`에
`crcOn=true`를 하드코딩한다. `lora_rf.h`의 `RF_CRC_ON=false`는 DX-LR02 시절부터
내려온 메시 설정인데, 이 노드만 CRC를 켜고 쏘게 된다.

실사용에는 문제가 없다. LoRa explicit header 모드에서는 CRC 유무가 패킷 헤더에
들어가고 수신측은 자기 설정이 아니라 **헤더를 따른다**. 그래서 CRC를 끈 기존
노드들도 우리 패킷을 정상 디코드하고, 덤으로 CRC 검증까지 받는다. 반대 방향
(그들 → 우리)은 원래대로 CRC 없이 지나간다.

**LLCC68은 SF5–SF11만 된다.** SX1262와 달리 SF12가 없고, SF10/SF11은 BW ≥ 250 kHz를
요구한다. 현재 PHY(SF9 / BW125)는 안전한 범위 안이고, `lora_rf.h`에
`LLCC68_SF_IS_LEGAL` 컴파일 타임 체크를 걸어놨다. 원본 프로젝트가 SF12를 쓰던
시절 설정으로 되돌리면 이 어서트에 걸린다.

**반이중이다.** 송신 중에는 수신을 못 한다. Zephyr 드라이버는 모뎀을 배타
자원으로 잡기 때문에 송신 전에 비동기 RX를 반드시 취소해야 하고, 멀티 청크
메시지 하나를 보내는 동안(SF9에서 수 초) 이 노드는 귀머거리가 된다. 원본
페이저도 같은 방식이라 동작상 차이는 없다.

---

## 파일 배치

```
boards/minew/me25ls02/     보드 정의 (devicetree, pinctrl, Kconfig)
app/
  prj.conf                 공통 설정
  initiator.conf           CS initiator 역할
  reflector.conf           CS reflector 역할
  Kconfig                  APP_* 옵션
  src/
    main.c                 초기화 + CS→LoRa 브리지
    lora_rf.h              공유 PHY 파라미터 (다른 노드들과 반드시 일치)
    lora_link.{c,h}        메시징, 프레이밍, 비컨, 이웃 테이블
    relay.{c,h}            R| 엔벨로프와 dedup
    cs_initiator.c         Channel Sounding initiator
    cs_reflector.c         Channel Sounding reflector
    cs_none.c              CS 비활성 빌드용 스텁
    cs_ranging.h           위 셋의 공통 API
    node_cfg.{c,h}         NVS 영속 노드 identity
    shell_cmds.c           `pager ...` 셸 명령
docker/
  setup.sh                 NCS 워크스페이스 1회 구성
  build.sh                 역할별 빌드
  ncs.sh                   컨테이너 안에서 임의 명령 실행
```
