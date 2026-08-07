# ME25LS02 하드웨어 노트

Minew ME25LS02 (`ME25LS02_LLCC68SX1262_Datasheet_K_EN.pdf`, v1.0.0, 2025-05-08) 에서
읽어낸 내용과, 보드 정의를 그렇게 쓴 근거. 데이터시트가 자기 자신과 어긋나는 곳이
두 군데 있어서 그 부분을 특히 자세히 적어둔다.

## 구성

| 항목 | 값 |
| --- | --- |
| MCU | nRF54L15 (Cortex-M33 128 MHz + RISC-V VPR), 1.5 MB RRAM, 256 KB RAM |
| LoRa | LLCC68 (SX1262 레지스터 호환), SPI 슬레이브 |
| BLE | 6.0, Channel Sounding 지원, PCB 안테나 + U.FL |
| LoRa 안테나 | `LR_ANT` 핀 (모듈 34번), 외부 안테나 필수 |
| 전원 | 1.7–5.5 V, 권장 3.3 V. TX 156 mA / RX 15 mA |
| 크기 | 25 × 15 × 3.2 mm |

**USB는 없다.** 데이터시트 3페이지가 "supports USB, UART, and I2C"라고 쓰지만
nRF54L15에는 USB 컨트롤러가 없다. 콘솔·셸·로그는 전부 UART로 나가고, 플래싱은
SWD(J-Link 또는 nRF54L15 DK의 온보드 디버거)로만 된다.

## nRF54L15 ↔ LLCC68 배선

데이터시트 9페이지 회로도의 네트 목록에서 그대로 옮긴 것:

| LLCC68 신호 | nRF54L15 핀 | devicetree |
| --- | --- | --- |
| SCK | P2.01 | `spi00` pinctrl `SPIM_SCK` |
| MOSI | P2.02 | `spi00` pinctrl `SPIM_MOSI` |
| MISO | P2.04 | `spi00` pinctrl `SPIM_MISO` |
| NSS | P2.05 | `&spi00 { cs-gpios = <&gpio2 5 ...> }` |
| DIO1 (IRQ) | P0.00 | `dio1-gpios` |
| BUSY | P0.01 | `busy-gpios` |
| NRESET | P0.02 | `reset-gpios` |
| DIO2 → ANT_SW1 | (칩 내부, R3 0Ω) | `dio2-tx-enable` |
| ANT_SW2 | P0.03 | `antenna-enable-gpios` |

SPI는 SPIM00에 물려 있다. nRF54L15에서 P2.xx 핀을 쓸 수 있는 SPI 인스턴스가
SPIM00이고, 마침 nRF54L15 DK의 `spi00` 기본 배치와 같은 핀들이다.

### ✅ SPI_SWAP — 해결됨 (2026-08-06 실기 판정)

데이터시트가 자기모순이었다:

- **9페이지 회로도 네트 목록**: `P2.02 — MISO`, `P2.04 — MOSI` → **틀림**
- **6페이지 핀 정의 표**: `P2.02: LoRa_MOSI`, `P2.04: LoRa_MISO` → **맞음**

처음엔 회로도 넷리스트 쪽을 따랐는데(넷리스트가 손으로 채운 표보다 신뢰도가
높다는 추론), 실기에서 SX1262가 SPI에 완전히 침묵했다(`pager radioreg`:
GetStatus=0x00, 전 레지스터 0x00 — MISO를 아무도 안 몰던 것). pinctrl에서
MOSI=P2.02, MISO=P2.04로 맞바꾸자 GetStatus=0x52, sync word 레지스터
0x0740=0x14 정독, LoRa TX(HB 비컨·SOF/EOF 메시지) 성공.

교훈: 이 데이터시트에선 **6페이지 표가 진실**이었다. err -11(EAGAIN,
TxDone 안 옴)의 근본 원인도 이것 — 드라이버 init은 write-only라 죽은 SPI
위에서도 "성공"하고, TX 시도에서만 티가 난다. 진단은 `pager radioreg`
(SX126xGetStatus + sync word 리드백)가 2분 만에 끝내준다.

### RF 스위치

안테나 경로는 FM8625H SPDT(U3) 하나로 갈린다.

- `VCTL`(넷 ANT_SW1) ← LLCC68 **DIO2**. 칩이 직접 제어하므로 펌웨어는
  `SetDIO2AsRfSwitchCtrl`만 켜주면 된다 (Zephyr에서는 `dio2-tx-enable`).
  High = ANT↔RF2 (TX 경로), Low = ANT↔RF1 (RX 경로).
- `VDD`(넷 ANT_SW2) ← **P0.03**. 스위치 자체의 전원이라 RF를 쓰는 동안 High여야
  한다. 데이터시트 주석도 "Set High Level or VCC". 하드웨어로 고정하고 싶으면
  R5(0Ω, P0.03 연결)를 떼고 R4를 실장해 VDD_RADIO에 직결하면 되고, 그때는
  devicetree에서 `antenna-enable-gpios`를 지우면 된다.

### TCXO 없음

Y3는 XTA/XTB에 걸린 평범한 32 MHz **크리스털**이고, LLCC68의 DIO3는 어디에도
연결돼 있지 않다. 그래서 devicetree에 `dio3-tcxo-voltage`를 **넣으면 안 된다**.
넣으면 라디오가 영원히 켜지지 않을 오실레이터의 안정화를 기다리며 멈춘다.

### 클럭

- **Y1 32 MHz (HFXO)** — 외부 로드 커패시터 MC12/MC13이 `NC`(미실장)다.
  → SoC 내부 로드 캡 사용. `load-capacitors = "internal"`.
  15 pF은 Nordic 레퍼런스 값이라 실측 트리밍 여지가 있다.
- **Y2 32.768 kHz (LFXO)** — MC14/MC15가 실장돼 있다.
  → `load-capacitors = "external"`.

### ⚠️ LFXO_DEAD_ON_CARRIER — ME25LE02 위에서는 LFXO를 쓸 수 없다 (2026-08-06 실측)

ME25LE02 캐리어 보드는 **XL1/XL2에 해당하는 P1.00/P1.01을 핀헤더로 그대로
뽑아놨다.** 32.768 kHz 크리스털 발진 노드에 핀헤더 스텁이 달리면 부하가 틀어져
정상 발진이 안 된다. 실측 증거:

- BLE(MPSL) 빌드가 `K32SRC_XTAL`로 LFXO를 요청하면 CLOCK은 STARTED를
  보고하지만(`LFCLK.STAT=0x10001` @0x5010E44C), **GRTC SYSCOUNTER
  (@0x500E2720)의 실제 진행 속도가 1 MHz가 아니라 ~14 kHz 상당(71배 느림)**
  으로 측정됐다. 커널 시간이 벽시계 136초당 2초만 흘렀다.
- 그 결과 광고 간격·스캔 윈도우·연결 앵커·SMP 타임아웃이 전부 수십 배로
  틀어져, "광고는 폰에 보이는데 아무도 연결이 안 되는" 괴증상이 됐다.
  (LoRa-only 빌드는 아무도 LFXO를 안 켜므로 멀쩡했다 — 그래서 하루 종일
  CS 빌드에서만 증상이 났다.)

**대응**: initiator/reflector conf에 `CONFIG_CLOCK_CONTROL_NRF_K32SRC_RC=y` +
`_500PPM=y` (보정된 내부 RC, BLE 스펙 ±500 ppm 이내). 커스텀 보드에서
XL1/XL2를 외부로 빼지 않으면 LFXO로 복귀 가능 — CS 정밀도에는 크리스털이
더 좋으므로 양산 보드에서는 반드시 복귀할 것.

## 외부로 나오는 핀

모듈 심볼(36핀) 기준으로 쓸 수 있는 것:

```
P0.04                     (핀 31)
P1.02 P1.03               (핀 15, 16)  ← NFC1/NFC2 겸용
P1.04 P1.05 P1.06 P1.07   (핀 22, 21, 14, 12)
P1.08 P1.09 P1.10 P1.11   (핀 13, 30, 28, 27)
P1.12 P1.13 P1.14 P1.15   (핀 29, 25, 24, 23)
P2.00 P2.03               (핀 11, 10)
P2.06 P2.07 P2.08 P2.09 P2.10   (핀 8, 9, 5, 6, 7)
SWDIO SWDCLK nRESET       (핀 3, 4, 2)
```

이 중 **P1.04(TX) / P1.05(RX)** 를 콘솔 UART로 잡았다. 모듈 가장자리에서 서로
붙어 있고(핀 22/21), nRF54L15 DK의 `uart20` 배치와 같아서 나중에 DK로 크로스
테스트할 때 헷갈릴 일이 없다.

P1.00 / P1.01은 LFXO(XL1/XL2)가 가져가므로 GPIO로 못 쓴다. P0.00–P0.03은
LLCC68이, P2.01/P2.02/P2.04/P2.05도 LLCC68이 가져간다.

6페이지 핀 정의 표는 `P0.02 - P0.04`와 `P2.01 - P2.02`, `P2.04`를 전부 범용
GPIO로 적어두었지만, 그중 P0.02(NRESET)·P0.03(ANT_SW2)·P2.01·P2.02·P2.04·P2.05는
실제로는 LoRa 전용이다. **실제로 남는 GPIO는 표가 말하는 것보다 적다.**

## 실물 확인 사항 (2026-07-31)

실제 도착한 보드에서 확인된 것:

- **모듈 마킹 `1N62TD-5`** — 즉 **SX1262** 변종(LLCC68 아님) + **EU868 매칭**(-5).
  - SX1262라서 devicetree의 `semtech,sx1262`가 문자 그대로 맞고, LLCC68의
    SF5–SF11 제약도 사라진다 (`lora_rf.h`의 LLCC68 어서트는 SF9에서 무해).
  - **868 매칭 회로에 922 MHz를 쏘는 상태**다 (기존 KR920 메시 호환을 위해
    922 유지 결정). 정합 손실로 출력·감도가 떨어지므로, 링크버짓이 아쉬우면
    이 지점부터 의심할 것. 제대로 하려면 KR920(-7) 변종을 구해야 한다.
- **ME25LE02 베이스보드**($2)에는 **CH343P USB-UART 브리지**가 있다. USB-C →
  CH343 → 점퍼(TXD↔P1.04, RXD↔P1.05) → 모듈. 즉 콘솔은 USB-C 하나로 끝난다.
  펌웨어의 uart20(P1.04/P1.05, 115200)과 그대로 맞물린다.
  - ⚠️ **시리얼 포트를 여는 순간 모듈이 리셋된다** (CH343 DTR/RTS → NRST
    오토리셋 배선, 2026-08-06 실기 확인: 포트 열고 조회하면 uptime이 항상
    0–2초). 명령마다 포트를 여닫는 툴은 보드를 계속 재부팅시켜 BLE 세션을
    다 죽인다. 콘솔은 반드시 **한 번 열고 유지**하는 방식으로 쓸 것
    (scratchpad의 serialmon.py 참고). USB-C 데이터도 한쪽 방향만 붙는
    개체가 있으니 열거 안 되면 커넥터를 뒤집어 볼 것.
  - 실크의 TXD/RXD가 모듈 기준인지 브리지 기준인지 불명 — 콘솔이 침묵하면
    `me25ls02-pinctrl.dtsi`의 uart20 TX/RX를 맞바꿔볼 것.
  - 플래싱은 여전히 SWD 전용이다. CH343은 콘솔만 통과시킨다.
- 베이스보드 뒷면 실크: 좌열 GND, P1.09, P1.12, P1.10, P1.11, P1.13, P1.14,
  P1.15, P2.01, P2.02, P2.04, GND, USB_5V, GND / 우열 SWDIO, SWDCLK, P2.08,
  P2.10, P2.09, P2.06, P2.07, P1.07, P1.01, P1.00, P1.06, P1.02, P1.03, VCC, GND.
  **SWDIO/SWDCLK가 핀헤더로 나와 있다** — J-Link는 여기에 물리면 된다.

## 주파수 대역

품번 끝자리로 밴드가 고정 출하된다. 이 프로젝트는 **KR920 (품번 `-7`)** 기준이고,
`app/src/lora_rf.h`의 922.0 MHz가 그 값이다. 다른 밴드 모듈에 그대로 구우면
정합 회로 바깥에서 송신하게 되므로 출력과 감도가 같이 죽는다.

| 끝자리 | 밴드 | | 끝자리 | 밴드 |
| --- | --- | --- | --- | --- |
| 0 | AS923 | | 5 | EU868 (863–870) |
| 1 | AU915 (915–928) | | 6 | IN865 (865–867) |
| 2 | CN470 (470–510) | | **7** | **KR920 (920–923)** |
| 3 | CN779 (779–787) | | 8 | RU864 (864–870) |
| 4 | EU433 (433) | | 9 | US915 (902–928) |

## 참고

- 데이터시트: <https://en.minewsemi.com/file/ME25LS02_LLCC68&SX1262_Datasheet_K_EN.pdf>
- 제품 페이지: <https://en.minewsemi.com/lora-module/llcc68-nrf54l15-me25ls02>
