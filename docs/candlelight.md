# CANable 2.0 Pro: slcan → candleLight 펌웨어 전환

## 왜 바꾸나

| | slcan (현재) | candleLight (gs_usb) |
|---|---|---|
| 방식 | CAN 프레임을 문자열로 바꿔 USB 시리얼로 전송 | 네이티브 USB, 리눅스 커널 `gs_usb` 드라이버 |
| `can0` 생성 | 매번 `slcand` 실행 필요 | 꽂으면 자동 |
| 지연·처리량 | 프레임이 많으면 지연·누락 (6축 `--hold` 시험에서 MKS 응답 95~98%) | 낮은 지연, 1 Mbps 버스를 충분히 처리 |
| 에러 프레임 | 거의 보고 안 됨 | bus-off, no-ACK 등 보고 → 드라이버 안전 검사에 활용 |

## 1. 보드 확인

"CANable 2.0 Pro"는 판매처마다 보드가 다를 수 있습니다. **판매처 페이지에서 MCU(보통 STM32G431)와 candleLight 지원 여부, DFU(부트) 모드 진입 방법**을 먼저 확인하세요.
slcan 펌웨어는 같은 방법으로 언제든 다시 올릴 수 있으므로 되돌리는 것도 가능합니다.

## 2. 펌웨어 업데이트 (Chrome/Chromium 브라우저)

1. CANable을 버스에서 분리합니다 (모터 전원도 끄는 것을 권장).
2. **DFU 모드로 연결**: 보드의 BOOT 버튼(또는 점퍼)을 누른 채 USB를 꽂습니다.
   리눅스에서 `lsusb`에 `STMicroelectronics STM Device in DFU Mode`가 보이면 성공.
3. Chrome에서 **canable.io의 펌웨어 업데이터** 페이지를 열고, 보드 종류에서 CANable 2.0, 펌웨어에서 **candleLight**를 선택해 업데이트합니다.
   - 리눅스에서 브라우저가 DFU 장치에 접근하지 못하면 udev 권한이 필요할 수 있습니다:
     ```bash
     echo 'SUBSYSTEMS=="usb", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="df11", MODE="0666"' | sudo tee /etc/udev/rules.d/50-stm32-dfu.rules
     sudo udevadm control --reload-rules
     ```
   - 브라우저 대신 `dfu-util`로 직접 올리는 방법도 있습니다 (판매처 안내 참고).
4. BOOT 버튼을 떼고 USB를 다시 꽂습니다.

## 3. 확인

```bash
sudo dmesg | tail -5          # gs_usb ... 메시지
ip link show can0             # can0가 자동으로 생겨야 함
```

이제 `slcand`는 필요 없습니다. 비트레이트만 설정하고 올리면 됩니다:
```bash
sudo ip link set can0 type can bitrate 1000000 restart-ms 100
sudo ip link set can0 txqueuelen 1000
sudo ip link set can0 up
```

## 4. (선택) 꽂으면 자동으로 1 Mbps로 올라오게

systemd-networkd 사용:
```bash
sudo tee /etc/systemd/network/80-can0.network <<'EOF'
[Match]
Name=can0

[CAN]
BitRate=1M
RestartSec=100ms
EOF
echo 'SUBSYSTEM=="net", ACTION=="add", KERNEL=="can0", ATTR{tx_queue_len}="1000"' | sudo tee /etc/udev/rules.d/80-can0.rules
sudo systemctl enable --now systemd-networkd
sudo udevadm control --reload-rules
```
CANable을 다시 꽂으면 `can0`가 1 Mbps, txqueuelen 1000으로 자동으로 올라옵니다.

## 5. 전환 후 비교 시험

```bash
ros2 run gc_arm_drivers gc_motor_cli bustest --ak 101,102,103 --mks 1,2,3 --rate 100 --duration 10 --hold
```
slcan 기준(MKS 응답 95~98%, 지연 약 3 ms, 최대 8.8 ms)과 비교합니다. 에러 프레임 수(`err=`)도 이제 의미 있는 값이 나옵니다.
