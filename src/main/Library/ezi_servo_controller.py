import socket
import threading
import queue
import time
from typing import Optional, Dict, Tuple

FRAME_HEADER = 0xAA

CMD_MOVE_ABS_POS       = 0x34
CMD_MOVE_INC_POS       = 0x35
CMD_POS_ABS_OVERRIDE   = 0x38
CMD_POS_INC_OVERRIDE   = 0x39

CMD_MOVE_VELOCITY      = 0x37
CMD_VELOCITY_OVERRIDE  = 0x3A
CMD_MOVE_VELOCITY_EX   = 0x82
CMD_SERVO_ALARM_RESET  = 0x2B

CMD_MOVE_STOP          = 0x31
CMD_EMERGENCY_STOP     = 0x32
CMD_GET_ACTUAL_POS     = 0x53
CMD_GET_ACTUAL_VEL     = 0x55
CMD_CLEAR_POSITION     = 0x56
CMD_SERVO_ENABLE       = 0x2A
CMD_MOVE_PAUSE         = 0x58

CMD_GET_AXIS_STATUS     = 0x40
CMD_GET_IO_AXIS_STATUS  = 0x41
CMD_GET_MOTION_STATUS   = 0x42
CMD_GET_ALL_STATUS      = 0x43

CMD_SET_IO_INPUT = 0x21
IN_MASK_SERVOON = 0x00020000
IN_MASK_PAUSE   = 0x00040000
IN_MASK_ESTOP   = 0x00200000


COMM_STATUS_TEXT = {
    0x00: "OK",
    0x80: "Frame type error (unknown command)",
    0x81: "Data error / ROM R/W error / out of range",
    0x82: "Response frame error (out of spec)",
    0x85: "Running command failure (wrong condition)",
    0x86: "RESET failure (already reset by external input)",
    0x87: "Servo ON fail (alarm occurring)",
    0x88: "Servo ON fail (emergency stop)",
    0x89: "Servo ON fail (Servo ON mapped to external input)",
}

STATUS_FLAG_MASKS = {
    "ERRORALL":        0x00000001,
    "HWPOSILMT":       0x00000002,
    "HWNEGALMT":       0x00000004,
    "SWPOGILMT":       0x00000008,
    "SWNEGALMT":       0x00000010,
    "ERRPOSOVERFLOW":  0x00000080,
    "ERROVERCURRENT":  0x00000100,
    "ERROVERSPEED":    0x00000200,
    "ERRPOSTRACKING":  0x00000400,
    "ERROVERLOAD":     0x00000800,
    "ERROVERHEAT":     0x00001000,
    "ERRBACKEMF":      0x00002000,
    "ERRMOTORPOWER":   0x00004000,
    "ERRINPOSITION":   0x00008000,
    "EMGSTOP":         0x00010000,
    "SLOWSTOP":        0x00020000,
    "ORIGINRETURNING": 0x00040000,
    "INPOSITION":      0x00080000,
    "SERVOON":         0x00100000,
    "ALARMRESET":      0x00200000,
    "PTSTOPED":        0x00400000,
    "ORIGINSENSOR":    0x00800000,
    "ZPULSE":          0x01000000,
    "ORIGINRETOK":     0x02000000,
    "MOTIONDIR":       0x04000000,
    "MOTIONING":       0x08000000,
    "MOTIONPAUSE":     0x10000000,
    "MOTIONACCEL":     0x20000000,
    "MOTIONDECEL":     0x40000000,
    "MOTIONCONST":     0x80000000,
}


class _Pending:
    __slots__ = ("expect_sync", "expect_cmd", "event", "resp", "created_ts")

    def __init__(self, expect_sync: int, expect_cmd: int):
        self.expect_sync = expect_sync
        self.expect_cmd = expect_cmd
        self.event = threading.Event()
        self.resp: bytes = b""
        self.created_ts = time.time()


class EziServoController:
    """
    TCP stream, frame format:
      TX: [AA][LEN][SYNC][RSV=00][CMD][DATA...]
          LEN = (SYNC+RSV+CMD+DATA) = 3 + len(DATA)

      RX: [AA][LEN][SYNC][RSV=00][CMD][COMM_STATUS][RESP_DATA...]
    """

    def __init__(
        self,
        ip: str,
        port: int,
        ppr: int = 10000,
        timeout: float = 1.0,
        debug: bool = False,
        strict_sync: bool = True,
        tolerant_cmd_match: bool = False,
        recv_chunk: int = 4096,
        command_retries: int = 2,
        command_retry_gap: float = 0.003,
    ):
        self.ip_address = ip
        self.port = int(port)
        self.PPR = int(ppr)
        self.debug = debug
        self.strict_sync = strict_sync
        self.tolerant_cmd_match = tolerant_cmd_match
        self._default_timeout = float(timeout)
        self._recv_chunk = int(recv_chunk)

        self._command_retries = int(command_retries)
        self._command_retry_gap = float(command_retry_gap)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(self._default_timeout)
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except Exception:
            pass
        self.sock.connect((self.ip_address, self.port))

        self._sync_lock = threading.Lock()
        self.sync_no = 0

        self._pending_lock = threading.Lock()
        self._pending_by_sync: Dict[int, _Pending] = {}

        self._rx_lock = threading.Lock()
        self._rx_buffer = bytearray()

        self._tx_q: "queue.Queue[Tuple[int, bytes, _Pending, float]]" = queue.Queue()
        self._stop_evt = threading.Event()

        self._last_position = 0

        self._tx_thread = threading.Thread(target=self._tx_loop, name="ezi_tcp_tx", daemon=True)
        self._rx_thread = threading.Thread(target=self._rx_loop, name="ezi_tcp_rx", daemon=True)
        self._tx_thread.start()
        self._rx_thread.start()

    # ----------------- helpers -----------------
    def _hex(self, data: bytes) -> str:
        return " ".join(f"{b:02X}" for b in data)

    def _u32(self, value: int) -> bytes:
        return int(value).to_bytes(4, "little", signed=False)

    def _s32(self, value: int) -> bytes:
        return int(value).to_bytes(4, "little", signed=True)

    def _u16(self, value: int) -> bytes:
        return int(value).to_bytes(2, "little", signed=False)

    def _rpm_to_pps(self, rpm: float, pulses_per_rev: Optional[int] = None) -> int:
        ppr = int(pulses_per_rev) if pulses_per_rev is not None else self.PPR
        return int(abs(float(rpm)) * ppr / 60.0)

    def _pps_to_rpm(self, pps: int, pulses_per_rev: Optional[int] = None) -> float:
        ppr = int(pulses_per_rev) if pulses_per_rev is not None else self.PPR
        return float(pps) * 60.0 / float(ppr)

    def _next_sync(self) -> int:
        with self._sync_lock:
            self.sync_no = (self.sync_no + 1) & 0xFF
            return self.sync_no

    def _build_tx(self, cmd: int, data: bytes) -> Tuple[int, bytes]:
        sync = self._next_sync()
        length = 3 + len(data)
        pkt = bytes([FRAME_HEADER, length, sync, 0x00, cmd]) + data
        return sync, pkt

    def _parse_rx(self, resp: bytes) -> dict:
        out = {
            "ok": False,
            "ok_header": False,
            "ok_len": False,
            "header": None,
            "length": None,
            "sync": None,
            "rsv": None,
            "cmd": None,
            "comm_status": None,
            "resp_data": b"",
        }
        if not resp or len(resp) < 6:
            return out

        out["header"] = resp[0]
        out["length"] = resp[1]
        out["sync"] = resp[2]
        out["rsv"] = resp[3]
        out["cmd"] = resp[4]
        out["comm_status"] = resp[5]
        out["resp_data"] = resp[6:]
        out["ok_header"] = (resp[0] == FRAME_HEADER)
        out["ok_len"] = (len(resp) == 2 + resp[1])
        out["ok"] = out["ok_header"] and out["ok_len"]
        return out

    def _comm_ok(self, resp: bytes, expect_cmd: int, expect_sync: int) -> bool:
        p = self._parse_rx(resp)
        if not p["ok"]:
            if self.debug:
                print(f"[RX] bad frame: {resp.hex() if resp else None}")
            return False

        if p["cmd"] != expect_cmd:
            if self.debug:
                print(f"[RX] CMD mismatch exp=0x{expect_cmd:02X} got=0x{p['cmd']:02X} raw={resp.hex()}")
            return False

        if self.strict_sync and p["sync"] != expect_sync:
            if self.debug:
                print(f"[RX] SYNC mismatch exp={expect_sync} got={p['sync']} raw={resp.hex()}")
            return False

        st = p["comm_status"]
        if st != 0 and self.debug:
            print(f"[COMM_STATUS] 0x{st:02X} {COMM_STATUS_TEXT.get(st, 'Unknown')}")
        return st == 0

    def _request_ok_retry(
        self,
        cmd: int,
        data: bytes = b"",
        timeout: Optional[float] = None,
        retries: Optional[int] = None,
        retry_gap: Optional[float] = None,
    ) -> bool:
        use_retries = self._command_retries if retries is None else int(retries)
        use_gap = self._command_retry_gap if retry_gap is None else float(retry_gap)

        for attempt in range(use_retries + 1):
            expect_sync, resp = self._request(cmd, data, timeout=timeout)
            ok = self._comm_ok(resp, cmd, expect_sync) if resp else False
            if ok:
                return True

            if self.debug:
                print(
                    f"[RETRY] cmd=0x{cmd:02X} attempt={attempt + 1}/{use_retries + 1} "
                    f"ip={self.ip_address}:{self.port}"
                )

            if attempt < use_retries:
                time.sleep(use_gap)

        return False

    # ----------------- TCP stream framing -----------------
    def _rx_fill(self) -> None:
        chunk = self.sock.recv(self._recv_chunk)
        if not chunk:
            raise ConnectionError("TCP socket closed by peer")
        with self._rx_lock:
            self._rx_buffer.extend(chunk)

    def _try_take_one_frame(self) -> Optional[bytes]:
        with self._rx_lock:
            buf = self._rx_buffer

            if len(buf) < 2:
                return None

            if buf[0] != FRAME_HEADER:
                idx = buf.find(bytes([FRAME_HEADER]))
                if idx == -1:
                    buf.clear()
                    return None
                del buf[:idx]
                if len(buf) < 2:
                    return None

            ln = buf[1]
            total = 2 + ln
            if len(buf) < total:
                return None

            frame = bytes(buf[:total])
            del buf[:total]
            return frame

    # ----------------- threads -----------------
    def _tx_loop(self) -> None:
        while not self._stop_evt.is_set():
            try:
                cmd, packet, pending, deadline = self._tx_q.get(timeout=0.1)
            except queue.Empty:
                continue

            if self._stop_evt.is_set():
                break

            if time.time() > deadline:
                pending.resp = b""
                pending.event.set()
                self._tx_q.task_done()
                continue

            try:
                if self.debug:
                    print(f"[TCP TX] {self.ip_address}:{self.port}  {self._hex(packet)}")
                self.sock.sendall(packet)
            except Exception as e:
                if self.debug:
                    print(f"[TX ERR] {e}")
                pending.resp = b""
                pending.event.set()
            finally:
                self._tx_q.task_done()

    def _rx_loop(self) -> None:
        old_to = self.sock.gettimeout()
        self.sock.settimeout(0.2)

        try:
            while not self._stop_evt.is_set():
                frame = self._try_take_one_frame()

                if frame is None:
                    try:
                        self._rx_fill()
                    except socket.timeout:
                        continue
                    except OSError:
                        break
                    except Exception as e:
                        if self.debug and (not self._stop_evt.is_set()):
                            print(f"[RX ERR] {e}")
                        break
                    continue

                if self.debug:
                    print(f"[TCP RX] {self.ip_address}:{self.port}  {self._hex(frame)}")

                p = self._parse_rx(frame)
                if not p["ok"]:
                    continue

                sync = int(p["sync"])
                cmd = int(p["cmd"])
                delivered = False

                with self._pending_lock:
                    pend = self._pending_by_sync.pop(sync, None)
                    if pend is not None:
                        pend.resp = frame
                        pend.event.set()
                        delivered = True

                if (not delivered) and self.tolerant_cmd_match:
                    with self._pending_lock:
                        target_sync = None
                        target_pend = None
                        for s, pend in self._pending_by_sync.items():
                            if pend.expect_cmd == cmd:
                                target_sync = s
                                target_pend = pend
                                break
                        if target_pend is not None:
                            self._pending_by_sync.pop(target_sync, None)
                            target_pend.resp = frame
                            target_pend.event.set()

        finally:
            try:
                self.sock.settimeout(old_to)
            except Exception:
                pass

    # ----------------- core request API -----------------
    def _request(self, cmd: int, data: bytes = b"", timeout: Optional[float] = None) -> Tuple[int, bytes]:
        to = self._default_timeout if timeout is None else float(timeout)

        expect_sync, packet = self._build_tx(cmd, data)
        pending = _Pending(expect_sync=expect_sync, expect_cmd=cmd)

        with self._pending_lock:
            self._pending_by_sync[expect_sync] = pending

        deadline = time.time() + to
        self._tx_q.put((cmd, packet, pending, deadline))

        ok = pending.event.wait(to)
        if not ok:
            with self._pending_lock:
                self._pending_by_sync.pop(expect_sync, None)
            if self.debug:
                print(f"[TIMEOUT] cmd=0x{cmd:02X} sync={expect_sync}")
            return expect_sync, b""

        return expect_sync, pending.resp

    def _decode_status_flags(self, flags: int) -> Dict[str, bool]:
        return {name: bool(flags & mask) for name, mask in STATUS_FLAG_MASKS.items()}

    # =============================================================
    # STATUS
    # =============================================================
    def get_axis_status(self, timeout: Optional[float] = None) -> Dict[str, object]:
        expect_sync, resp = self._request(CMD_GET_AXIS_STATUS, b"", timeout=timeout)
        p = self._parse_rx(resp)
        if not resp or not p["ok"] or p["cmd"] != CMD_GET_AXIS_STATUS:
            return {"ok": False, "comm_status": None, "flags_raw": 0, "flags": {}}

        if self.strict_sync and p["sync"] != expect_sync:
            return {"ok": False, "comm_status": int(p["comm_status"]), "flags_raw": 0, "flags": {}}

        if p["comm_status"] != 0 or len(p["resp_data"]) < 4:
            return {"ok": False, "comm_status": int(p["comm_status"]), "flags_raw": 0, "flags": {}}

        flags_raw = int.from_bytes(p["resp_data"][:4], "little", signed=False)
        return {
            "ok": True,
            "comm_status": int(p["comm_status"]),
            "flags_raw": flags_raw,
            "flags": self._decode_status_flags(flags_raw),
        }

    def get_io_axis_status(self, timeout: Optional[float] = None) -> Dict[str, object]:
        expect_sync, resp = self._request(CMD_GET_IO_AXIS_STATUS, b"", timeout=timeout)
        p = self._parse_rx(resp)
        if not resp or not p["ok"] or p["cmd"] != CMD_GET_IO_AXIS_STATUS:
            return {"ok": False, "comm_status": None, "input_raw": 0, "output_raw": 0, "flags_raw": 0, "flags": {}}

        if self.strict_sync and p["sync"] != expect_sync:
            return {"ok": False, "comm_status": int(p["comm_status"]), "input_raw": 0, "output_raw": 0, "flags_raw": 0, "flags": {}}

        if p["comm_status"] != 0 or len(p["resp_data"]) < 12:
            return {"ok": False, "comm_status": int(p["comm_status"]), "input_raw": 0, "output_raw": 0, "flags_raw": 0, "flags": {}}

        in_raw = int.from_bytes(p["resp_data"][0:4], "little", signed=False)
        out_raw = int.from_bytes(p["resp_data"][4:8], "little", signed=False)
        flags_raw = int.from_bytes(p["resp_data"][8:12], "little", signed=False)

        return {
            "ok": True,
            "comm_status": int(p["comm_status"]),
            "input_raw": in_raw,
            "output_raw": out_raw,
            "flags_raw": flags_raw,
            "flags": self._decode_status_flags(flags_raw),
        }

    def get_motion_status(self, timeout: Optional[float] = None) -> Dict[str, object]:
        expect_sync, resp = self._request(CMD_GET_MOTION_STATUS, b"", timeout=timeout)
        p = self._parse_rx(resp)

        if not resp or not p["ok"] or p["cmd"] != CMD_GET_MOTION_STATUS:
            return {
                "ok": False,
                "comm_status": None,
                "command_pos": 0,
                "actual_pos": self._last_position,
                "pos_error": 0,
                "actual_vel_pps": 0,
                "pt_no": 0,
            }

        if self.strict_sync and p["sync"] != expect_sync:
            return {
                "ok": False,
                "comm_status": int(p["comm_status"]),
                "command_pos": 0,
                "actual_pos": self._last_position,
                "pos_error": 0,
                "actual_vel_pps": 0,
                "pt_no": 0,
            }

        if p["comm_status"] != 0 or len(p["resp_data"]) < 20:
            return {
                "ok": False,
                "comm_status": int(p["comm_status"]),
                "command_pos": 0,
                "actual_pos": self._last_position,
                "pos_error": 0,
                "actual_vel_pps": 0,
                "pt_no": 0,
            }

        d = p["resp_data"]
        command_pos = int.from_bytes(d[0:4], "little", signed=True)
        actual_pos = int.from_bytes(d[4:8], "little", signed=True)
        pos_error = int.from_bytes(d[8:12], "little", signed=True)
        actual_vel_pps = int.from_bytes(d[12:16], "little", signed=True)
        pt_no = int.from_bytes(d[16:20], "little", signed=False)

        self._last_position = actual_pos

        return {
            "ok": True,
            "comm_status": int(p["comm_status"]),
            "command_pos": command_pos,
            "actual_pos": actual_pos,
            "pos_error": pos_error,
            "actual_vel_pps": actual_vel_pps,
            "pt_no": pt_no,
        }

    def get_motion_status_rpm(self, pulses_per_rev: Optional[int] = None, timeout: Optional[float] = None) -> Dict[str, object]:
        st = self.get_motion_status(timeout=timeout)
        ppr = self.PPR if pulses_per_rev is None else int(pulses_per_rev)
        st["actual_vel_rpm"] = self._pps_to_rpm(int(st.get("actual_vel_pps", 0)), ppr)
        return st

    # =============================================================
    # POSITION
    # =============================================================
    def move_to_absolute(self, position: int, rpm: float, timeout: Optional[float] = None) -> bool:
        speed_pps = self._rpm_to_pps(rpm)
        data = self._s32(position) + self._u32(speed_pps)
        return self._request_ok_retry(CMD_MOVE_ABS_POS, data, timeout=timeout)

    def move_incremental(self, distance: int, rpm: float, timeout: Optional[float] = None) -> bool:
        speed_pps = self._rpm_to_pps(rpm)
        data = self._s32(distance) + self._u32(speed_pps)
        return self._request_ok_retry(CMD_MOVE_INC_POS, data, timeout=timeout)

    def move_incremental_override(self, distance: int, rpm: float, timeout: Optional[float] = None) -> bool:
        speed_pps = self._rpm_to_pps(rpm)
        data = self._s32(distance) + self._u32(speed_pps)
        return self._request_ok_retry(CMD_POS_INC_OVERRIDE, data, timeout=timeout)

    def get_actual_position(self, timeout: Optional[float] = None) -> int:
        expect_sync, resp = self._request(CMD_GET_ACTUAL_POS, b"", timeout=timeout)
        p = self._parse_rx(resp)
        if not resp or not (p["ok"] and p["cmd"] == CMD_GET_ACTUAL_POS and p["comm_status"] == 0):
            return self._last_position
        if self.strict_sync and p["sync"] != expect_sync:
            return self._last_position
        if len(p["resp_data"]) < 4:
            return self._last_position
        self._last_position = int.from_bytes(p["resp_data"][:4], "little", signed=True)
        return self._last_position

    # =============================================================
    # VELOCITY (Jog)
    # =============================================================
    def move_velocity_rpm(self, rpm: float, direction: int, pulses_per_rev: int = 10000, timeout: Optional[float] = None) -> bool:
        pps = self._rpm_to_pps(rpm, pulses_per_rev)
        dir_byte = 1 if direction > 0 else 0
        data = self._u32(pps) + bytes([dir_byte])
        return self._request_ok_retry(CMD_MOVE_VELOCITY, data, timeout=timeout)

    def velocity_override_rpm(self, rpm: float, pulses_per_rev: int = 10000, timeout: Optional[float] = None) -> bool:
        pps = self._rpm_to_pps(rpm, pulses_per_rev)
        data = self._u32(pps)
        return self._request_ok_retry(CMD_VELOCITY_OVERRIDE, data, timeout=timeout)

    def move_velocity_ex_rpm(
        self,
        rpm: float,
        direction: int = 1,
        accel_decel_time_ms: int = 800,
        pulses_per_rev: int = 10000,
        use_custom_accel: bool = True,
        timeout: Optional[float] = None,
    ) -> bool:
        pps = self._rpm_to_pps(rpm, pulses_per_rev)
        dir_byte = 1 if direction > 0 else 0

        if use_custom_accel:
            flag = 0x0002
            t = max(1, min(9999, int(accel_decel_time_ms)))
        else:
            flag = 0x0000
            t = 1

        data = self._u32(pps) + bytes([dir_byte]) + self._u32(flag) + self._u16(t) + bytes(26)
        return self._request_ok_retry(CMD_MOVE_VELOCITY_EX, data, timeout=timeout)

    # =============================================================
    # READ VELOCITY
    # =============================================================
    def get_actual_velocity(self, timeout: Optional[float] = None) -> int:
        expect_sync, resp = self._request(CMD_GET_ACTUAL_VEL, b"", timeout=timeout)
        p = self._parse_rx(resp)
        if not resp or not (p["ok"] and p["cmd"] == CMD_GET_ACTUAL_VEL and p["comm_status"] == 0):
            return 0
        if self.strict_sync and p["sync"] != expect_sync:
            return 0
        if len(p["resp_data"]) < 4:
            return 0
        return int.from_bytes(p["resp_data"][:4], "little", signed=True)

    def get_actual_velocity_rpm(self, pulses_per_rev: int = 10000, timeout: Optional[float] = None) -> float:
        return self.get_actual_velocity(timeout=timeout) * 60.0 / float(pulses_per_rev)

    # =============================================================
    # UTILS
    # =============================================================
    def stop(self, timeout: Optional[float] = None) -> bool:
        return self._request_ok_retry(CMD_MOVE_STOP, b"", timeout=timeout)

    def emergency_stop(self, timeout: Optional[float] = None) -> bool:
        return self._request_ok_retry(CMD_EMERGENCY_STOP, b"", timeout=timeout)

    def set_servo_enable(self, enable: bool, timeout: Optional[float] = None) -> bool:
        data = bytes([1 if enable else 0])
        return self._request_ok_retry(CMD_SERVO_ENABLE, data, timeout=timeout)

    def reset_alarm(self, timeout: Optional[float] = None) -> bool:
        return self._request_ok_retry(CMD_SERVO_ALARM_RESET, b"", timeout=timeout)

    def clear_position(self, timeout: Optional[float] = None) -> bool:
        return self._request_ok_retry(CMD_CLEAR_POSITION, b"", timeout=timeout)

    def move_pause(self, pause_start: bool, timeout: Optional[float] = None) -> bool:
        data = bytes([1 if pause_start else 0])
        return self._request_ok_retry(CMD_MOVE_PAUSE, data, timeout=timeout)

    def set_io_input(self, set_mask: int = 0, clear_mask: int = 0, timeout: Optional[float] = None) -> bool:
        data = self._u32(int(set_mask) & 0xFFFFFFFF) + self._u32(int(clear_mask) & 0xFFFFFFFF)
        return self._request_ok_retry(CMD_SET_IO_INPUT, data, timeout=timeout)

    def io_clear_pause_estop_set_servoon(self, timeout: Optional[float] = None) -> bool:
        set_mask = IN_MASK_SERVOON
        clear_mask = IN_MASK_PAUSE | IN_MASK_ESTOP
        return self.set_io_input(set_mask=set_mask, clear_mask=clear_mask, timeout=timeout)

    def close(self) -> None:
        self._stop_evt.set()

        with self._pending_lock:
            for _, pending in list(self._pending_by_sync.items()):
                try:
                    pending.resp = b""
                    pending.event.set()
                except Exception:
                    pass
            self._pending_by_sync.clear()

        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except Exception:
            pass

        try:
            self.sock.close()
        except Exception:
            pass

        try:
            self._tx_thread.join(timeout=1.0)
        except Exception:
            pass

        try:
            self._rx_thread.join(timeout=1.0)
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()