# RoboDK 베어링 최종 검사와 양품 이송

RB5-850 로봇팔이 베어링의 씰을 검사하고 모의 진동 지수에 따라 제품을 분류한다. 양품은 Omron LD-250에 실어 포장 구역으로 보낸다. 두 로봇은 하나의 RoboDK 스테이션에서 동작한다.

![베어링 3개의 검사와 LD-250 양품 이송 시뮬레이션](bearing_cell_edu/results/simulation.gif)

## 실행

Windows에 교육용 라이선스가 활성화된 RoboDK와 Python 3.11을 준비한다. 저장소 전체를 내려받은 뒤 루트의 `교육용_베어링셀_실행.cmd`를 실행한다. 첫 실행 시 필요한 Python 패키지를 설치한다.

RoboDK에서 시작하려면 `bearing_cell_edu/Bearing_QC_Edu.rdk`를 열고 스테이션 트리에서 `Start_Edu_Cell`을 실행한다. 수동 재검과 관제 화면 사용법은 [실행 안내](bearing_cell_edu/README.md)에 있다.

## 시운전 결과

| 제품 | 검사 결과 | 시뮬레이션 종료 위치 |
| --- | --- | --- |
| B001 | 씰 정상, 진동 지수 통과 | 포장 구역에 도착한 LD-250 상판 |
| B002 | 씰 누락 | 불량 위치 NG 01 |
| B003 | 응답 지연으로 보류 후 재검, 진동 지수 초과 | 불량 위치 NG 02 |

씰은 RoboDK 카메라 영상에서 OpenCV로 판정한다. 진동 검사는 시나리오에 지정한 입력값을 사용한다. 제품별 좌표와 검사·운송 이벤트는 [시운전 기록](bearing_cell_edu/results/test_result.json)에서 확인할 수 있다.

[교육용 시나리오 문서 다운로드](베어링_최종검사와_양품이송_RoboDK_교육용_시나리오.docx)
