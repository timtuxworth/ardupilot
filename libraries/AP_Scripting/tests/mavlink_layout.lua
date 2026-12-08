-- Run by test.Rover.ScriptingMAVLink using ArduPilot's embedded Lua.
assert(string.packsize('j') == 4 and string.packsize('n') == 4)
local mav = require('MAVLink/mavlink_msgs')
-- Independent wire CRC fixtures for all signing/source-width/target flags.
local checksums = {0x94ce, 0x3662, 0xb1b5, 0x878e, 0xa192, 0x2ef4, 0x468d, 0x9a1d}
local msg_map = {[76]='COMMAND_LONG'}
-- The header and payload as returned by mavlink:receive_message()
local function receive_message(flags, source, target, payload, checksum)
  local header = {
    msgid = 76, compid = 11, magic = 253, seq = 0, incompat_flags = flags, compat_flags = 0,
    checksum = checksum, sysid = uint32_t(source),
  }
  if flags & 4 ~= 0 then header.target_sysid = uint32_t(target) end
  if flags & 1 ~= 0 then header.signature = string.rep('\1', 13) end
  return header, payload
end
for flags=0,7 do
  local source = flags & 2 ~= 0 and 0xabcdef12 or 42
  local target = flags & 4 ~= 0 and 0xfedcba98 or 7
  local payload = string.pack('<fffffffHBBB', 1,2,3,4,5,6,7,300, flags & 4 ~= 0 and 255 or target, 250, 1)
  local header, body = receive_message(flags, source, target, payload, checksums[flags+1])
  local msg = assert(mav.decode_payload(header, body, msg_map))
  assert(msg.sysid == source and msg.command == 300)
  assert(msg.compid == 11 and msg.confirmation == 1)
  assert(msg.target_sysid == nil or msg.target_sysid == target)
  assert((msg.target_sysid ~= nil) == (flags & 4 ~= 0))
  assert(msg.target_component == 250)
  assert((msg.signature ~= nil) == (flags & 1 ~= 0))
  -- unknown incompatibility flags, a bad checksum and a bad payload are rejected
  header.incompat_flags = flags | 128
  assert(mav.decode_payload(header, body, msg_map) == nil)
  header.incompat_flags = flags
  header.checksum = checksums[flags+1] ~ 1
  assert(mav.decode_payload(header, body, msg_map) == nil)
  header.checksum = checksums[flags+1]
  assert(mav.decode_payload(header, body:sub(1, -2) .. '\2', msg_map) == nil)
  -- an unknown message is not decoded
  assert(mav.decode_payload(header, body, {}) == nil)
end
-- MAVLink 2 drops trailing zero bytes from the payload, decode restores them.
do
  local payload = string.pack('<fffffffHBBB', 1,2,3,4,5,6,7,300,7,250,0)
  local trimmed = payload:sub(1, -2)
  local wire = string.pack('<BBBB', #trimmed, 0, 0, 0) .. string.pack('<BBI3', 42, 11, 76) .. trimmed
  local header = receive_message(0, 42, 7, trimmed, mav.generateCRC(wire .. string.char(152)))
  local msg = assert(mav.decode_payload(header, trimmed, msg_map))
  assert(msg.confirmation == 0 and msg.target_component == 250 and msg.payload_length == #trimmed)
end
-- MAVLink 1 messages have a different wire header
do
  local payload = string.pack('<fffffffHBBB', 1,2,3,4,5,6,7,300,7,250,1)
  local wire = string.pack('<BBBBB', #payload, 0, 42, 11, 76) .. payload
  local header = {msgid = 76, compid = 11, magic = 254, seq = 0, incompat_flags = 0, compat_flags = 0,
                  checksum = mav.generateCRC(wire .. string.char(152)), sysid = uint32_t(42)}
  local msg = assert(mav.decode_payload(header, payload, msg_map))
  assert(msg.protocol_version == 1 and msg.command == 300)
end
-- Legacy C storage is 291 bytes, regardless of MAVLink wire version.
local legacy_payload = string.pack('<fffffffHBBB', 1,2,3,4,5,6,7,300,7,250,1)
for _, magic in ipairs({253, 254}) do
  local header = string.pack('<I2BBBBBBB', 0, magic, #legacy_payload, 0, 0, 0, 42, 11)
  local data = header .. string.pack('<I3', 76) .. legacy_payload .. string.rep('\0', 264 - #legacy_payload + 15)
  assert(#data == 291)
  local decoded, offset = mav.decode_header(data)
  assert(decoded.sysid == 42 and decoded.compid == 11 and decoded.msgid == 76)
  assert(offset == 13 and decoded.target_sysid == nil)
end
-- PARAM_SET as received by param-lockdown and config_profiles. Only the first
-- 22 bytes are needed so a payload without the trailing type byte still unpacks
do
  local payload = string.pack('<fBBc16B', 123.5, 1, 1, 'CRUISE_SPEED', 9)
  local value, _, _, name = string.unpack('<fBBc16', payload)
  assert(value == 123.5 and name:gsub('%z','') == 'CRUISE_SPEED')
end
-- Extension fields a script does not set, e.g. ones added after it was
-- written, are encoded as zero, or as an empty string for char arrays.
-- Any other unset field raises an error naming it.
do
  local id, payload = mav.encode('COMMAND_ACK', {command = 300, result = 4})
  assert(id == 77 and payload == string.pack('<HBBi4BB', 300, 4, 0, 0, 0, 0))
  local ok, err = pcall(mav.encode, 'COMMAND_LONG', {
    target_sytem = 1, target_component = 1, command = 400, confirmation = 0,
    param1 = 1, param2 = 0, param3 = 0, param4 = 0, param5 = 0, param6 = 0, param7 = 0,
  })
  assert(not ok and string.find(err, 'target_system', 1, true), err)
  package.loaded['MAVLink/mavlink_msg_ENCODE_TEST'] = {
    id = 1, crc_extra = 0, extensions_start = 1,
    fields = {{ 'value', '<f' }, { 'name', '<c4' }, { 'data', '<B', 2 }},
  }
  id, payload = mav.encode('ENCODE_TEST', {value = 1.5})
  assert(id == 1 and payload == string.pack('<fc4BB', 1.5, '', 0, 0))
  ok, err = pcall(mav.encode, 'ENCODE_TEST', {})
  assert(not ok and string.find(err, 'value', 1, true), err)
  package.loaded['MAVLink/mavlink_msg_ENCODE_TEST'] = nil
end
print('MAVLink layout and target tests passed')
