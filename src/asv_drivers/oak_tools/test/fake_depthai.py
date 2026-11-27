"""A fake `depthai` module (v3 API) for running oak_probe end to end without a camera.

Every fake object records which attribute the probe touched, under the name of the real
depthai class it stands for, and every method records its keyword arguments. The test
then checks each recorded name against the installed depthai package, so a typo or an API
change in the probe fails CI instead of failing on the bench with the camera attached.
"""

import datetime
import time
from types import SimpleNamespace

import numpy as np

ACCESSES = set()     # (real class path, attribute)
KWARGS = set()       # (real class path, method, kwarg)


class Rec:
    REAL = ""

    def __getattribute__(self, name):
        if not name.startswith("_"):
            ACCESSES.add((type(self).REAL, name))
        return object.__getattribute__(self, name)


def kw(real, method, **kwargs):
    for k in kwargs:
        KWARGS.add((real, method, k))


class Enum(SimpleNamespace):
    pass


class EnumValue:
    def __init__(self, name, value):
        self.name, self.value = name, value

    def __repr__(self):
        return self.name

    def __hash__(self):
        return hash(self.name)

    def __eq__(self, other):
        return isinstance(other, EnumValue) and other.name == self.name


def make_enum(real, *names):
    cls = type("Enum_" + real.replace(".", "_"), (Rec,), {"REAL": real})
    e = cls()
    for i, n in enumerate(names):
        object.__setattr__(e, n, EnumValue(n, i))
    return e


T0 = time.monotonic()


def clock_now():
    return datetime.timedelta(seconds=time.monotonic())


# ------------------------------------------------------------------------ messages

class EncodedFrame(Rec):
    REAL = "EncodedFrame"

    def __init__(self, seq, ts):
        self._seq, self._ts = seq, ts

    def getSequenceNum(self):
        return self._seq

    def getTimestamp(self):
        return self._ts

    def getData(self):
        return np.zeros(70000 if self._seq % 30 == 0 else 9000, np.uint8)

    def getFrameType(self):
        return MODULE.EncodedFrame.FrameType.I if self._seq % 30 == 0 else MODULE.EncodedFrame.FrameType.P

    def getExposureTime(self):
        return datetime.timedelta(microseconds=850)

    def getSensitivity(self):
        return 120


class ImgFrame(Rec):
    REAL = "ImgFrame"

    def __init__(self, seq, ts, kind):
        self._seq, self._ts, self._kind = seq, ts, kind

    def getSequenceNum(self):
        return self._seq

    def getTimestamp(self):
        return self._ts

    def getFrame(self):
        d = np.zeros((800, 1280), np.uint16)
        d[400:, :] = 6000
        d[360:440, 576:704] = 5000
        return d

    def getWidth(self):
        return 640

    def getHeight(self):
        return 400

    def getStride(self):
        return 640

    def getPlaneHeight(self):
        return 400

    def getData(self):
        return np.full(640 * 400 * 3 // 2, 128, np.uint8)


class _Avg(Rec):
    def __init__(self, **vals):
        for k, v in vals.items():
            object.__setattr__(self, k, v)


class ChipTemperature(_Avg):
    REAL = "ChipTemperature"


class CpuUsage(_Avg):
    REAL = "CpuUsage"


class MemoryInfo(_Avg):
    REAL = "MemoryInfo"


class SystemInformation(Rec):
    REAL = "SystemInformation"

    def __init__(self):
        object.__setattr__(self, "chipTemperature", ChipTemperature(average=61.5))
        object.__setattr__(self, "leonCssCpuUsage", CpuUsage(average=0.31))
        object.__setattr__(self, "leonMssCpuUsage", CpuUsage(average=0.22))
        object.__setattr__(self, "ddrMemoryUsage", MemoryInfo(used=150 * 1048576))


# -------------------------------------------------------------------------- queues

class MessageQueue(Rec):
    REAL = "MessageQueue"

    def __init__(self, kind, fps):
        self._kind, self._fps = kind, fps
        self._start = None
        self._seq = 0

    def tryGet(self):
        if self._start is None:
            self._start = time.monotonic()
        due = int((time.monotonic() - self._start) * self._fps)
        if self._seq >= due:
            return None
        self._seq += 1
        ts = clock_now() - datetime.timedelta(milliseconds=45)
        if self._kind == "enc":
            return EncodedFrame(self._seq, ts)
        if self._kind == "sys":
            return SystemInformation()
        return ImgFrame(self._seq, ts, self._kind)


class Output(Rec):
    REAL = "Node.Output"

    def __init__(self, kind, fps):
        self._kind, self._fps = kind, fps

    def link(self, other):
        pass

    def createOutputQueue(self, maxSize=16, blocking=False):
        return MessageQueue(self._kind, self._fps)


class Input(Rec):
    REAL = "Node.Input"


# --------------------------------------------------------------------------- nodes

class Camera(Rec):
    REAL = "node.Camera"

    def build(self, boardSocket):
        self._socket = boardSocket
        return self

    def requestOutput(self, size, type=None, resizeMode=None, fps=None, enableUndistortion=None):
        kw("node.Camera", "requestOutput", size=size, type=type, resizeMode=resizeMode, fps=fps,
           enableUndistortion=enableUndistortion)
        return Output("preview" if tuple(size) == (640, 400) else "img", fps or 30.0)


class VideoEncoder(Rec):
    REAL = "node.VideoEncoder"

    def build(self, input, frameRate=30.0, profile=None, keyframeFrequency=30):
        kw("node.VideoEncoder", "build", input=input, frameRate=frameRate, profile=profile,
           keyframeFrequency=keyframeFrequency)
        object.__setattr__(self, "out", Output("enc", frameRate))
        return self

    def setBitrateKbps(self, kbps):
        pass


class _Filter(Rec):
    pass


class PostProcessing(Rec):
    REAL = "StereoDepthConfig.PostProcessing"

    def __init__(self):
        for name, real in (("speckleFilter", "SpeckleFilter"), ("thresholdFilter", "ThresholdFilter"),
                           ("brightnessFilter", "BrightnessFilter")):
            f = type(real, (_Filter,), {"REAL": "StereoDepthConfig.PostProcessing." + real})()
            object.__setattr__(self, name, f)


class StereoDepthConfig(Rec):
    REAL = "StereoDepthConfig"

    def __init__(self):
        object.__setattr__(self, "postProcessing", PostProcessing())


class StereoDepth(Rec):
    REAL = "node.StereoDepth"

    def build(self, left, right, presetMode=None):
        object.__setattr__(self, "depth", Output("depth", left._fps))
        object.__setattr__(self, "inputAlignTo", Input())
        object.__setattr__(self, "initialConfig", StereoDepthConfig())
        return self

    def setLeftRightCheck(self, v):
        pass

    def setSubpixel(self, v):
        pass

    def setExtendedDisparity(self, v):
        pass

    def setOutputSize(self, w, h):
        pass


class SystemLogger(Rec):
    REAL = "node.SystemLogger"

    def __init__(self):
        object.__setattr__(self, "out", Output("sys", 1.0))

    def setRate(self, hz):
        pass


class Pipeline(Rec):
    REAL = "Pipeline"

    def __init__(self, device):
        self._device = device

    def create(self, cls):
        return cls()

    def start(self):
        pass

    def stop(self):
        pass


# -------------------------------------------------------------------------- device

class CalibrationHandler(Rec):
    REAL = "CalibrationHandler"

    def getCameraIntrinsics(self, sock, w, h):
        f = 1104.0 * w / 1920.0
        return [[f, 0.0, w / 2.0 - 1.5], [0.0, f, h / 2.0 + 2.0], [0.0, 0.0, 1.0]]

    def getDistortionModel(self, sock):
        return EnumValue("Perspective", 0)

    def getDistortionCoefficients(self, sock):
        return [-0.2, 0.05, 0.0, 0.0, 0.0] + [0.0] * 9

    def getBaselineDistance(self, a, b, useSpecTranslation):
        y = {"CAM_A": 0.0, "CAM_B": 10.0, "CAM_C": -5.0}   # cm along the body y axis
        return y[b.name] - y[a.name]

    def getStereoLeftCameraId(self):
        return MODULE.CameraBoardSocket.CAM_B

    def getStereoRightCameraId(self):
        return MODULE.CameraBoardSocket.CAM_C

    def getCameraExtrinsics(self, a, b, useSpecTranslation):
        return [[1, 0, 0, -15.0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]

    def eepromToJsonFile(self, path):
        with open(path, "w") as f:
            f.write("{}")


class DeviceInfo(Rec):
    REAL = "DeviceInfo"

    def __init__(self):
        object.__setattr__(self, "name", "1.2.3")
        object.__setattr__(self, "state", EnumValue("X_LINK_UNBOOTED", 0))
        object.__setattr__(self, "protocol", MODULE.XLinkProtocol.X_LINK_USB_VSC)

    def getDeviceId(self):
        return "19443010A1B2C3D400"


class Device(Rec):
    REAL = "Device"

    def __init__(self, info=None, speed=None):
        self._info = info

    @staticmethod
    def getAllAvailableDevices():
        ACCESSES.add(("Device", "getAllAvailableDevices"))
        return [DeviceInfo()]

    def getDeviceInfo(self):
        return self._info

    def getBootloaderVersion(self):
        return None

    def getDeviceId(self):
        return "19443010A1B2C3D400"

    def getDeviceName(self):
        return "OAK-D-LR"

    def getProductName(self):
        return "OAK-D-LR"

    def getPlatformAsString(self):
        return "RVC2"

    def getUsbSpeed(self):
        return MODULE.UsbSpeed.SUPER

    def getCameraSensorNames(self):
        s = MODULE.CameraBoardSocket
        return {s.CAM_A: "AR0234", s.CAM_B: "AR0234", s.CAM_C: "AR0234"}

    def getConnectedIMU(self):
        return "BNO086"

    def readCalibration(self):
        return CalibrationHandler()

    def close(self):
        pass


class Clock(Rec):
    REAL = "Clock"

    @staticmethod
    def now():
        ACCESSES.add(("Clock", "now"))
        return clock_now()


class _Ns(Rec):
    pass


def build_module():
    m = type("FakeDepthai", (Rec,), {"REAL": ""})()
    set_ = lambda k, v: object.__setattr__(m, k, v)  # noqa: E731
    set_("CameraBoardSocket", make_enum("CameraBoardSocket", "CAM_A", "CAM_B", "CAM_C"))
    set_("UsbSpeed", make_enum("UsbSpeed", "UNKNOWN", "LOW", "FULL", "HIGH", "SUPER", "SUPER_PLUS"))
    set_("XLinkProtocol", make_enum("XLinkProtocol", "X_LINK_USB_VSC", "X_LINK_TCP_IP"))
    set_("ImgResizeMode", make_enum("ImgResizeMode", "CROP", "STRETCH", "LETTERBOX"))
    img = type("ImgFrameNs", (Rec,), {"REAL": "ImgFrame"})()
    object.__setattr__(img, "Type", make_enum("ImgFrame.Type", "NV12", "RAW16", "GRAY8"))
    set_("ImgFrame", img)
    enc = type("EncodedFrameNs", (Rec,), {"REAL": "EncodedFrame"})()
    object.__setattr__(enc, "FrameType", make_enum("EncodedFrame.FrameType", "I", "P", "B", "Unknown"))
    set_("EncodedFrame", enc)
    vep = type("VEPNs", (Rec,), {"REAL": "VideoEncoderProperties"})()
    object.__setattr__(vep, "Profile", make_enum("VideoEncoderProperties.Profile", "H264_BASELINE", "H264_HIGH",
                                                 "H264_MAIN", "H265_MAIN", "MJPEG"))
    set_("VideoEncoderProperties", vep)
    node = type("NodeNs", (Rec,), {"REAL": "node"})()
    sd = StereoDepth
    sd.PresetMode = make_enum("node.StereoDepth.PresetMode", "FAST_ACCURACY", "FAST_DENSITY", "DEFAULT",
                              "FACE", "HIGH_DETAIL", "ROBOTICS")
    for k, v in (("Camera", Camera), ("VideoEncoder", VideoEncoder), ("StereoDepth", sd),
                 ("SystemLogger", SystemLogger)):
        object.__setattr__(node, k, v)
    set_("node", node)
    set_("Device", Device)
    set_("Pipeline", Pipeline)
    set_("Clock", Clock)
    return m


MODULE = build_module()
