# 파서 픽스처 — 실기 ME25LS02 콘솔 캡처 (2026-08-06~07)

전부 실제 하드웨어에서 그대로 캡처한 원본이다. ANSI 컬러 코드, 셸 프롬프트,
부팅 직후 바이너리 노이즈까지 실전 그대로 들어 있으니 파서는 이 파일들을
`--replay`로 먹여 검증할 것.

| 파일 | 내용 |
| --- | --- |
| `final.log` | CS 거리 스트림 대량 (`distance: ifft ...`) — 가장 큰 파일 |
| `p10ear.log` | 거리 스트림 + mesh MHB 송수신 + LoRa neighbour 혼합 |
| `x-p10.log` | 노드 간 mesh MHB 교차 수신 (`from 0x0011 (ttl 7, rssi -43)`) |
| `meshp11.log` | reflector 쪽: mesh 루프백 + CS 리포트 LoRa 수신 + neighbour |
| `meshrun.log` | 부팅 배너 → mesh up → CS 연결 → 첫 측정의 전체 시퀀스 |
| `success.log` | 짧은 부팅 시퀀스 (배너 → 스캔 시작) |
| `p11heal.log` | TX 장애(`err -11`) → `DIO1 unwedge` 경고 → 복구 시퀀스 |
| `verify.log` | 재연결 직후 CS 리포트 수신 + HB |
