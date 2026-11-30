# PX4 SITL 도커 컨테이너 쉘 명령어

## 개요

PX4 SITL이 도커 컨테이너 안에서 데몬 모드(`-d`)로 실행 중일 때,
`docker exec`와 `px4-commander` 바이너리를 통해 외부에서 명령을 전달할 수 있다.

---

## 기본 명령어 구조

```bash
sudo docker exec <컨테이너명> /PX4-Autopilot/build/px4_sitl_default/bin/px4-commander [옵션] <명령>
```

### 주요 명령어 예시

```bash
# arm
sudo docker exec px4_drone_0 /PX4-Autopilot/build/px4_sitl_default/bin/px4-commander arm

# takeoff
sudo docker exec px4_drone_0 /PX4-Autopilot/build/px4_sitl_default/bin/px4-commander takeoff

# land
sudo docker exec px4_drone_0 /PX4-Autopilot/build/px4_sitl_default/bin/px4-commander land
```

---

## 다중 인스턴스 (drone_1 이상)

`drone_1`처럼 PX4가 `-i 1` 이상의 인스턴스로 실행된 경우,
`px4-commander`에 `--instance` 옵션을 반드시 지정해야 한다.
지정하지 않으면 기본값(인스턴스 0)에 접속을 시도해 `ERROR [px4] PX4 server not running` 오류가 발생한다.

```bash
# drone_1 (인스턴스 1) takeoff
sudo docker exec px4_drone_1 /PX4-Autopilot/build/px4_sitl_default/bin/px4-commander --instance 1 takeoff
```

| 컨테이너 | DRONE_ID | --instance |
|----------|----------|------------|
| px4_drone_0 | 0 | 생략 가능 (기본값 0) |
| px4_drone_1 | 1 | `--instance 1` 필수 |
| px4_drone_N | N | `--instance N` 필수 |

---

## 트러블슈팅

### `ERROR [px4] PX4 server not running`

PX4 프로세스 실행 여부 확인:
```bash
sudo docker exec px4_drone_1 ps aux | grep px4
```

소켓 파일 존재 여부 확인:
```bash
sudo docker exec px4_drone_1 find /tmp -name "px4*"
```

정상 실행 중이라면 `/tmp/px4-sock-<N>` 파일이 존재해야 한다.
소켓이 있는데도 오류가 나면 `--instance N` 옵션 누락을 확인한다.

### `No such file or directory`

경로 확인:
```bash
sudo docker exec px4_drone_0 ls /PX4-Autopilot/build/px4_sitl_default/bin/
```

`px4-cli`는 존재하지 않으며, `px4-commander`를 사용해야 한다.

---

## 컨테이너 내부에서 직접 실행

```bash
sudo docker exec -it px4_drone_0 /bin/bash
# 컨테이너 안에서:
/PX4-Autopilot/build/px4_sitl_default/bin/px4-commander takeoff
```
