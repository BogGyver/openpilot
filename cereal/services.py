#!/usr/bin/env python3
from enum import IntEnum
from typing import Optional

RESERVED_PORT = 8022  # sshd
STARTING_PORT = 8001


def new_port(port: int):
  port += STARTING_PORT
  return port + 1 if port >= RESERVED_PORT else port


# 0.10.3: Queue size optimization for 10x memory efficiency (711MB -> 90MB)
class QueueSize(IntEnum):
  BIG = 10 * 1024 * 1024      # 10MB - video frames, large AI outputs
  MEDIUM = 2 * 1024 * 1024    # 2MB - high freq (CAN), livestream
  SMALL = 250 * 1024          # 250KB - most services


class Service:
  def __init__(self, port: int, should_log: bool, frequency: float, decimation: Optional[int] = None,
               queue_size: QueueSize = QueueSize.SMALL):
    self.port = port
    self.should_log = should_log
    self.frequency = frequency
    self.decimation = decimation
    self.queue_size = queue_size


services: dict[str, tuple] = {
  # service: (should_log, frequency, qlog decimation (optional), queue_size (optional))
  # note: the "EncodeIdx" packets will still be in the log
  "gyroscope": (True, 104., 104),
  "gyroscope2": (True, 100., 100),
  "accelerometer": (True, 104., 104),
  "accelerometer2": (True, 100., 100),
  "magnetometer": (True, 25., 25),
  "lightSensor": (True, 100., 100),
  "temperatureSensor": (True, 2., 200),
  "temperatureSensor2": (True, 2., 200),
  "gpsNMEA": (True, 9.),
  "deviceState": (True, 2., 1),
  "can": (True, 100., 2053, QueueSize.BIG),  # 0.10.3: decimation gives ~3 msgs in a full segment
  "controlsState": (True, 100., 10, QueueSize.MEDIUM),
  "selfdriveState": (True, 100., 10),  # 0.10.3: new service
  "pandaStates": (True, 10., 1),
  "peripheralState": (True, 2., 1),
  "radarState": (True, 20., 5),
  "roadEncodeIdx": (False, 20., 1),
  "liveTracks": (True, 20.),
  "sendcan": (True, 100., 139, QueueSize.MEDIUM),
  "logMessage": (True, 0.),
  "errorLogMessage": (True, 0., 1),
  "liveCalibration": (True, 4., 4),
  "liveTorqueParameters": (True, 4., 1),
  "liveDelay": (True, 4., 1),  # 0.10.3: new service
  "androidLog": (True, 0.),
  "carState": (True, 100., 10),
  "carControl": (True, 100., 10),
  "carOutput": (True, 100., 10),  # 0.10.3: new service
  "longitudinalPlan": (True, 20., 10),
  "driverAssistance": (True, 20., 20),  # 0.10.3: new service (LDW)
  "procLog": (True, 0.5, 15, QueueSize.BIG),
  "gpsLocationExternal": (True, 10., 10),
  "gpsLocation": (True, 1., 1),
  "ubloxGnss": (True, 10.),
  "qcomGnss": (True, 2.),
  "gnssMeasurements": (True, 10., 10),
  "clocks": (True, 0.1, 1),  # 0.10.3: updated frequency
  "ubloxRaw": (True, 20.),
  "liveLocationKalman": (True, 20., 5),
  "livePose": (True, 20., 4),  # 0.10.3: new service
  "liveParameters": (True, 20., 5),
  "cameraOdometry": (True, 20., 10),  # 0.10.3: updated decimation
  "lateralPlan": (True, 20., 5),
  "thumbnail": (True, 1 / 60., 1),  # 0.10.3: updated frequency
  "onroadEvents": (True, 1., 1),
  "carParams": (True, 0.02, 1),
  "roadCameraState": (True, 20., 20),
  "driverCameraState": (True, 20., 20),
  "driverEncodeIdx": (False, 20., 1),
  "driverStateV2": (True, 20., 10),
  "driverMonitoringState": (True, 20., 10),
  "wideRoadEncodeIdx": (False, 20., 1),
  "wideRoadCameraState": (True, 20., 20),
  "drivingModelData": (True, 20., 10),  # 0.10.3: new service
  "modelV2": (True, 20., None, QueueSize.BIG),
  "managerState": (True, 2., 1),
  "uploaderState": (True, 0., 1),
  "navInstruction": (True, 1., 10),
  "navRoute": (True, 0.),
  "navThumbnail": (True, 0.),
  "navModel": (True, 2., 4.),
  "mapRenderState": (True, 2., 1.),
  "uiPlan": (True, 20., 40.),
  "qRoadEncodeIdx": (False, 20.),
  "userFlag": (True, 0., 1),
  "userBookmark": (True, 0., 1),  # 0.10.3: new service (renamed from userFlag behavior)
  "microphone": (True, 10., 10),
  "soundPressure": (True, 10., 10),  # 0.10.3: new service
  "rawAudioData": (False, 20.),  # 0.10.3: new service
  "bookmarkButton": (True, 0., 1),  # 0.10.3: new service
  "audioFeedback": (True, 0., 1),  # 0.10.3: new service
  "gpsLocationTesla": (False, 0.),  # Tesla-specific: preserve

  # debug
  "uiDebug": (True, 0., 1),
  "testJoystick": (True, 0.),
  "alertDebug": (True, 20., 5),  # 0.10.3: new service
  "roadEncodeData": (False, 20., None, QueueSize.BIG),
  "driverEncodeData": (False, 20., None, QueueSize.BIG),
  "wideRoadEncodeData": (False, 20., None, QueueSize.BIG),
  "qRoadEncodeData": (False, 20., None, QueueSize.BIG),
  "livestreamWideRoadEncodeIdx": (False, 20.),
  "livestreamRoadEncodeIdx": (False, 20.),
  "livestreamDriverEncodeIdx": (False, 20.),
  "livestreamWideRoadEncodeData": (False, 20., None, QueueSize.MEDIUM),
  "livestreamRoadEncodeData": (False, 20., None, QueueSize.MEDIUM),
  "livestreamDriverEncodeData": (False, 20., None, QueueSize.MEDIUM),
  "customReservedRawData0": (True, 0.),
  "customReservedRawData1": (True, 0.),
  "customReservedRawData2": (True, 0.),
}


def _make_service(port: int, vals: tuple) -> Service:
  """Helper to create Service with variable-length tuple support."""
  should_log = vals[0]
  frequency = vals[1]
  decimation = vals[2] if len(vals) > 2 else None
  queue_size = vals[3] if len(vals) > 3 else QueueSize.SMALL
  # Handle case where decimation is a QueueSize (no decimation specified)
  if isinstance(decimation, QueueSize):
    queue_size = decimation
    decimation = None
  return Service(port, should_log, frequency, decimation, queue_size)


SERVICE_LIST = {name: _make_service(new_port(idx), vals) for
                idx, (name, vals) in enumerate(services.items())}


def build_header():
  h = ""
  h += "/* THIS IS AN AUTOGENERATED FILE, PLEASE EDIT services.py */\n"
  h += "#ifndef __SERVICES_H\n"
  h += "#define __SERVICES_H\n"

  h += "#include <map>\n"
  h += "#include <string>\n"

  h += "struct service { std::string name; int port; bool should_log; float frequency; int decimation; size_t queue_size; };\n"
  h += "static std::map<std::string, service> services = {\n"
  for k, v in SERVICE_LIST.items():
    should_log = "true" if v.should_log else "false"
    decimation = -1 if v.decimation is None else v.decimation
    h += '  { "%s", {"%s", %d, %s, %f, %d, %d}},\n' % \
         (k, k, v.port, should_log, v.frequency, decimation, v.queue_size)
  h += "};\n"

  h += "#endif\n"
  return h


if __name__ == "__main__":
  print(build_header())
