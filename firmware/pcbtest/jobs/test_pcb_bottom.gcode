; TwinTap test program
; generated 2026-12-19 08:23 from test_pcb.d356
; M20 id ax ay bx by = continuity (expect connected)
; M21 id ax ay bx by = isolation  (expect NOT connected)
; a = LEFT probe pad, b = RIGHT probe pad, board coordinates in mm
; board registration: origin [0.0, 0.0] rotation 0.0 deg mirror False
; WARNING pads placed for the bottom side up; CAD offset (156.163, -105.080) removed; extent 34.7 x 16.0 mm
G21 ; millimetres
G90 ; absolute
M20 1 -14.936 2.291 2.033 6.304 ; R3.2(/DI) - J2.3(/DI)
M20 2 -5.561 -3.846 17.337 -3.846 ; BT1.1#2(NET-(BT1-+)) - BT1.1(NET-(BT1-+))
M20 3 -10.395 -7.976 17.337 -3.846 ; SW1.2(NET-(BT1-+)) - BT1.1(NET-(BT1-+))
M20 4 -11.718 7.976 7.113 6.304 ; R1.2(NET-(J2-PIN_1)) - J2.1(NET-(J2-PIN_1))
M20 5 -13.395 -7.976 7.113 6.304 ; SW1.1(NET-(J2-PIN_1)) - J2.1(NET-(J2-PIN_1))
M21 6 -14.936 2.291 4.573 6.304 ; R3.2(/DI) - J2.2(GND)
M21 7 2.033 6.304 17.337 -3.846 ; J2.3(/DI) - BT1.1(NET-(BT1-+))
M21 8 -17.337 3.630 2.033 6.304 ; D1.2(NET-(D1-A)) - J2.3(/DI)
M21 9 -17.337 0.531 2.033 6.304 ; D1.1(NET-(D1-K)) - J2.3(/DI)
M21 10 -11.718 7.976 2.033 6.304 ; R1.2(NET-(J2-PIN_1)) - J2.3(/DI)
M21 11 -11.718 6.152 2.033 6.304 ; R1.1(NET-(J2-PIN_4)) - J2.3(/DI)
M21 12 -8.894 -7.976 4.573 6.304 ; SW1.3(D-(SW1-C-PAD3)) - J2.2(GND)
M21 13 -8.894 -7.976 17.337 -3.846 ; SW1.3(D-(SW1-C-PAD3)) - BT1.1(NET-(BT1-+))
M21 14 -8.894 -7.976 7.113 6.304 ; SW1.3(D-(SW1-C-PAD3)) - J2.1(NET-(J2-PIN_1))
M21 15 4.573 6.304 17.337 -3.846 ; J2.2(GND) - BT1.1(NET-(BT1-+))
M21 16 -17.337 3.630 -3.550 6.535 ; D1.2(NET-(D1-A)) - R2.2(GND)
M21 17 -17.337 0.531 -3.550 6.535 ; D1.1(NET-(D1-K)) - R2.2(GND)
M21 18 -11.718 7.976 4.573 6.304 ; R1.2(NET-(J2-PIN_1)) - J2.2(GND)
M21 19 -6.951 6.535 5.889 -3.846 ; R2.1(NET-(J2-PIN_4)) - BT1.2(GND)
M21 20 -17.337 3.630 17.337 -3.846 ; D1.2(NET-(D1-A)) - BT1.1(NET-(BT1-+))
M21 21 -17.337 0.531 17.337 -3.846 ; D1.1(NET-(D1-K)) - BT1.1(NET-(BT1-+))
M21 22 -5.561 -3.846 7.113 6.304 ; BT1.1#2(NET-(BT1-+)) - J2.1(NET-(J2-PIN_1))
M21 23 -0.507 6.304 17.337 -3.846 ; J2.4(NET-(J2-PIN_4)) - BT1.1(NET-(BT1-+))
M21 24 -17.337 3.630 7.113 6.304 ; D1.2(NET-(D1-A)) - J2.1(NET-(J2-PIN_1))
M21 25 -17.337 3.630 -0.507 6.304 ; D1.2(NET-(D1-A)) - J2.4(NET-(J2-PIN_4))
M21 26 -17.337 0.531 7.113 6.304 ; D1.1(NET-(D1-K)) - J2.1(NET-(J2-PIN_1))
M21 27 -17.337 0.531 -0.507 6.304 ; D1.1(NET-(D1-K)) - J2.4(NET-(J2-PIN_4))
M21 28 -6.951 6.535 7.113 6.304 ; R2.1(NET-(J2-PIN_4)) - J2.1(NET-(J2-PIN_1))
M30 ; park
