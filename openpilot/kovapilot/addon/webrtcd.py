"""KOVA addon for openpilot/system/webrtc/webrtcd.py: KovaLink camera offers that arrive over the comma VPN (12/21 vpncam A).

The comma runs tailscaled with --tun=userspace-networking (gateway/tailscale.py): there is no tailscale0 interface, and tailnet
UDP sent to the comma's 100.x address is handed by tailscaled to 127.0.0.1:<same port>. A VPN viewer session therefore binds its
ICE socket to 127.0.0.1 only, gathers without STUN, and answers with exactly one host candidate - the tailnet IPv4 the phone
already reached the gateway on. The media can then only travel through tailscaled: a loopback socket cannot send to the LAN,
LTE or the internet, so the session cannot fall back to a non-VPN path. Every other route keeps the stock session byte for byte.
webrtcd keeps one import, the route split, one rebuild call and one answer call, each marked # KOVA (docs/KOVA_UPSTREAM_LEDGER.md).
KOVA: VPN 시청(장푸님 12/21 15:35 승인, vpncam A안) - ICE 소켓은 127.0.0.1에만, STUN 없음, 답 후보 = 콤마 tailnet IPv4 하나.
"""
import copy
import ipaddress
import json

TAILNET = ipaddress.IPv4Network("100.64.0.0/10")
LOOPBACK = "127.0.0.1"
VPN_HOST_KEY = "kova_vpn_host"
CANDIDATE = "a=candidate:"


def tailnet_ipv4(value) -> str:
  """The canonical dotted 100.64.0.0/10 address, or ValueError."""
  if not isinstance(value, str):
    raise ValueError("VPN host must be a string")
  address = ipaddress.IPv4Address(value)
  if address not in TAILNET or str(address) != value:
    raise ValueError("VPN host must be a canonical tailnet IPv4 address")
  return value


def split_vpn_host(raw_body: bytes) -> tuple[bytes, str | None]:
  """Take kova_vpn_host out of a /kovalink/stream body (StreamRequestBody refuses unknown keys).

  A body without the key comes back as the same bytes, so the non-VPN request is exactly what it was. An invalid host raises
  ValueError; the caller answers 400 and no session is made."""
  try:
    payload = json.loads(raw_body)
  except ValueError:
    return raw_body, None
  if not isinstance(payload, dict) or VPN_HOST_KEY not in payload:
    return raw_body, None
  host = tailnet_ipv4(payload.pop(VPN_HOST_KEY))
  return json.dumps(payload).encode(), host


def rebuild_peer(stream) -> None:
  """Swap the not-yet-started PeerConnection of a teleoprtc stream for one bound to 127.0.0.1 with no ICE servers.

  teleoprtc pins a public STUN server in its Configuration (teleoprtc/stream.py WebRTCBaseStream.__init__). The new connection
  copies that configuration (force_media_transport, disable_auto_negotiation, max_message_size, ...) and changes only the ICE
  servers and the bind address, then re-attaches the callbacks WebRTCBaseStream.__init__ installs. The old connection never had
  a description, so it never gathered or sent anything; its callbacks are reset before close so its Closed state cannot end the
  new session."""
  from libdatachannel import PeerConnection

  old = stream.peer_connection
  config = old.config()  # libdatachannel-py: a live view of the old connection's configuration
  config.ice_servers = []
  config.bind_address = LOOPBACK
  new = PeerConnection(config)  # copies the configuration before the old connection goes away
  old.reset_callbacks()
  old.close()
  new.on_state_change(stream._on_connectionstatechange)
  new.on_gathering_state_change(stream._on_gatheringstatechange)
  new.on_data_channel(stream._on_incoming_datachannel)
  if stream.expected_incoming_camera_types or stream.expected_incoming_audio:
    new.on_track(stream._on_incoming_track)
  stream.peer_connection = new


def vpn_answer_sdp(sdp: str, host: str) -> str:
  """Keep only the loopback UDP host candidate, re-addressed to the comma tailnet IPv4; drop every other candidate.

  Fails closed (ValueError) unless exactly one loopback port remains, or when a connection line names any other address."""
  tailnet_ipv4(host)
  eol = "\r\n" if "\r\n" in sdp else "\n"
  lines, ports = [], set()
  for line in sdp.split(eol):
    if line.startswith(CANDIDATE):
      # a=candidate:<foundation> <component> <transport> <priority> <address> <port> typ <type> [...]
      fields = line[len(CANDIDATE):].split()
      if len(fields) >= 8 and fields[2].upper() == "UDP" and fields[4] == LOOPBACK and fields[6:8] == ["typ", "host"]:
        fields[4] = host
        ports.add(fields[5])
        lines.append(CANDIDATE + " ".join(fields))
      continue
    if line.startswith("c="):
      if line == f"c=IN IP4 {LOOPBACK}":
        line = f"c=IN IP4 {host}"
      elif line != "c=IN IP4 0.0.0.0":
        raise ValueError("VPN answer has an unexpected connection address")
    lines.append(line)
  if len(ports) != 1:
    raise ValueError("VPN answer needs exactly one loopback host candidate")
  return eol.join(lines)


def vpn_answer(answer, host: str):
  """The same answer object with the VPN candidate SDP (vpn_answer_sdp)."""
  rewritten = copy.copy(answer)
  rewritten.sdp = vpn_answer_sdp(answer.sdp, host)
  return rewritten
