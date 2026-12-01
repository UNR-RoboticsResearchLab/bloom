#!/usr/bin/env python3
"""Receive saved animation requests from the Bloom study and send them to M."""
import http.client
import ipaddress
import json
import logging
import os
import re
import time
import uuid
from collections import deque
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

BLOOM_URL = os.environ.get("BLOOM_ANIMATION_URL", "https://dev-bloom.unr.dev/api/rsr-study/animation-playback/robots")
LOGGER = logging.getLogger("bloom-animation")


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def call(client, url, *, token=None, body=None):
    headers = {"User-Agent": "Bloom-M-Animator/1.0"}
    if token:
        headers["Authorization"] = f"Bearer {token}"
    data = None
    if body is not None:
        data = json.dumps(body).encode()
        headers["Content-Type"] = "application/json"
    with client.open(Request(url, data=data, headers=headers, method="POST"), timeout=4) as response:
        if response.status == 204:
            return None
        if response.status in (200, 202):
            return json.load(response)
        raise ValueError(f"Unexpected response status {response.status}")


def publish(publisher, text):
    from std_msgs.msg import String
    if publisher.get_subscription_count() == 0:
        raise ValueError("The requested ROS subscriber is not ready")
    publisher.publish(String(data=text))


class RobotMicrophone:
    def __init__(self):
        self.recognizer = None
        self.started = False
        self.state = None
        self.transcripts = deque(maxlen=1)
        self.last_activity = time.monotonic()
        self.retry_at = 0.0

    def _session_started(self, _event):
        if self.started:
            self.state = "listening"

    def _recognizing(self, _event):
        self.last_activity = time.monotonic()

    def _recognized(self, event):
        if self.started and event.result.text.strip():
            self.last_activity = time.monotonic()
            self.transcripts.append(event.result.text.strip()[:500])

    def _canceled(self, event):
        if self.started:
            self.state = "error"
            LOGGER.warning("M microphone recognition canceled: %s", event.reason)

    def start(self):
        if self.started or time.monotonic() < self.retry_at:
            return
        import azure.cognitiveservices.speech as speech
        from ament_index_python.packages import get_package_share_directory
        from bloom_speech.mic_utils import find_alsa_capture_device

        if self.recognizer is None:
            path = Path(get_package_share_directory("bloom_speech")) / ".env"
            settings = dict(line.strip().split("=", 1) for line in path.read_text().splitlines()
                            if "=" in line and not line.lstrip().startswith("#")) if path.exists() else {}
            key = os.getenv("AZURE_TTS_KEY") or settings.get("AZURE_TTS_KEY", "").strip()
            region = os.getenv("AZURE_TTS_REGION") or settings.get("AZURE_TTS_REGION", "westus2").strip()
            device = find_alsa_capture_device()
            if not key or not device:
                raise ValueError("M microphone or speech configuration is unavailable")
            config = speech.SpeechConfig(subscription=key, region=region)
            config.speech_recognition_language = "en-US"
            self.recognizer = speech.SpeechRecognizer(
                speech_config=config, audio_config=speech.audio.AudioConfig(device_name=device))
            self.recognizer.session_started.connect(self._session_started)
            self.recognizer.recognizing.connect(self._recognizing)
            self.recognizer.recognized.connect(self._recognized)
            self.recognizer.canceled.connect(self._canceled)
            LOGGER.info("Selected M microphone: %s", device)

        self.started = True
        self.state = None
        self.last_activity = time.monotonic()
        self.recognizer.start_continuous_recognition_async().get()

    def stop(self, state=None):
        was_started = self.started
        self.started = False
        if was_started:
            self.recognizer.stop_continuous_recognition_async().get()
        self.transcripts.clear()
        self.state = state

    def tick(self):
        if self.state == "error" and self.started:
            self.stop("error")
            self.retry_at = time.monotonic() + 15
        self.start()


def main():
    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node("sassy_m_playback")
    tts = node.create_publisher(String, "/tts/speak", 10)
    face = node.create_publisher(String, "/face/command", 10)
    speech_state = {"done": False, "visemes": False}
    node.create_subscription(String, "/tts/done", lambda _msg: speech_state.update(done=True), 10)
    node.create_subscription(String, "/face/visemes", lambda _msg: speech_state.update(visemes=True), 10)

    def emotion(name):
        publish(face, json.dumps({"command": "set_emotion", "emotion": name}))

    def speak(text):
        speech_state.update(done=False, visemes=False)
        publish(tts, text)
        deadline = time.monotonic() + 48
        while not speech_state["done"] and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        return speech_state["done"] and speech_state["visemes"]
    robot = uuid.UUID(os.environ["BLOOM_ANIMATION_ROBOT_ID"])
    token = os.environ["BLOOM_ANIMATION_TOKEN"]
    if not re.fullmatch(r"[a-f0-9]{64}", token):
        raise ValueError("BLOOM_ANIMATION_TOKEN must be 64 lowercase hexadecimal characters")
    bridge = os.getenv("BLOOM_ANIMATION_BRIDGE", "http://127.0.0.1:5000").rstrip("/")
    address = urlsplit(bridge)
    if (address.scheme != "http" or address.path or address.query or address.fragment or
            address.username or not address.hostname or
            not (ipaddress.ip_address(address.hostname).is_loopback or
                 ipaddress.ip_address(address.hostname).is_link_local)):
        raise ValueError("Animation bridge must be a loopback or link-local HTTP IP address")
    client = build_opener(ProxyHandler({}), NoRedirect)
    endpoint = f"{BLOOM_URL}/{robot}"
    failures = (URLError, HTTPError, http.client.HTTPException, OSError, ValueError, KeyError, TypeError)
    logging.basicConfig(level=logging.INFO)
    previous_error = None
    microphone = RobotMicrophone()
    kiosk = None
    waiting_for_speech = 0.0
    face_listening = False
    next_heartbeat = 0.0
    kiosk_base = BLOOM_URL.split("/api/", 1)[0] + "/api/sassy-m/hands-free"
    while rclpy.ok():
        try:
            for _ in range(4):
                rclpy.spin_once(node, timeout_sec=0)
            if time.monotonic() >= next_heartbeat:
                heartbeat = call(client, f"{endpoint}/microphone", token=token,
                                 body={"link": kiosk, "state": microphone.state})
                link = heartbeat["link"] if heartbeat else None
                if link != kiosk:
                    microphone.stop()
                    kiosk = link
                    waiting_for_speech = 0.0
                next_heartbeat = time.monotonic() + 2
            command = call(client, f"{endpoint}/next", token=token, body={})
            previous_error = None
            if command is not None:
                command_id = uuid.UUID(command["id"])
                behavior = command["behavior"]
                started = False
                try:
                    speech = behavior.get("speech")
                    if speech is not None:
                        if not isinstance(speech, str) or not 1 <= len(speech) <= 1600:
                            raise ValueError("Unexpected speech payload")
                        microphone.stop("answering" if kiosk else None)
                        if kiosk:
                            call(client, f"{endpoint}/microphone", token=token,
                                 body={"link": kiosk, "state": microphone.state})
                        started = speak(speech)
                        waiting_for_speech = 0.0
                        microphone.state = None
                        next_heartbeat = 0.0
                    for key, path, field in (
                        ("script", "animate", "script"),
                        ("expressions", "expressions", "events"),
                    ):
                        if behavior[key]:
                            reply = call(client, f"{bridge}/{path}",
                                         body={field: behavior[key], "speed_scale": 1.0})
                            if reply is None or reply.get("status") != "started":
                                raise ValueError(f"{path} did not acknowledge playback")
                            started = True
                    if behavior.get("eyeGesture") == "side-eye":
                        emotion("blink")
                        time.sleep(0.2)
                        emotion("thinking")
                        time.sleep(1.4)
                        emotion("neutral")
                        time.sleep(0.3)
                        emotion("blink")
                        time.sleep(0.2)
                        emotion("neutral")
                        started = True
                    elif behavior.get("eyeGesture") == "idle":
                        emotion("blink")
                        time.sleep(0.2)
                        emotion("neutral")
                        started = True
                except failures as exc:
                    LOGGER.warning("Could not confirm command %s: %s", command_id, exc)
                    started = False
                call(client, f"{endpoint}/{command_id}/result", token=token, body={"started": started})
                LOGGER.info("Command %s %s", command_id, "started" if started else "unconfirmed")
            elif kiosk and time.monotonic() >= waiting_for_speech:
                if microphone.transcripts:
                    text = microphone.transcripts.popleft()
                    microphone.stop("answering")
                    result = call(client, f"{kiosk_base}/{kiosk}/ask", body={"text": text})
                    waiting_for_speech = time.monotonic() + 55 if result and result["speechQueued"] else 0.0
                    if not waiting_for_speech:
                        microphone.state = None
                else:
                    try:
                        microphone.tick()
                        if microphone.state == "listening" and time.monotonic() - microphone.last_activity > 24:
                            call(client, f"{kiosk_base}/{kiosk}/idle", body={})
                            microphone.last_activity = time.monotonic()
                    except (ImportError, RuntimeError, ValueError) as exc:
                        microphone.stop("error")
                        microphone.retry_at = time.monotonic() + 15
                        LOGGER.warning("M microphone is unavailable: %s", exc)

            listening = microphone.state == "listening"
            if listening != face_listening and face.get_subscription_count():
                publish(face, json.dumps({"command": "set_listening", "listening": listening}))
                face_listening = listening
        except failures as exc:
            microphone.stop()
            kiosk = None
            next_heartbeat = 0.0
            waiting_for_speech = 0.0
            error = str(exc)
            if previous_error != error:
                LOGGER.warning("Bloom playback connection: %s", error)
                previous_error = error
        time.sleep(1 if previous_error is None else 5)


if __name__ == "__main__":
    main()
