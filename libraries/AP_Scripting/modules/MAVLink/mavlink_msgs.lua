-- Auto generated MAVLink parsing script
local mavlink_msgs = {}

---Lookup the message id for a given message name
---@param msgname string
---@return integer -- message id
function mavlink_msgs.get_msgid(msgname)
  local message_map = require("MAVLink/mavlink_msg_" .. msgname)
  if not message_map then
    error("Unknown MAVLink message " .. msgname)
  end
  return message_map.id
end

---Return a object containing everything that is not the payload
---@param message any -- encoded message
---@return table
---@return integer -- offset of the payload in the message
function mavlink_msgs.decode_header(message)
  -- build up a map of the result
  local result = {}

  result.checksum = string.unpack("<H", message, 1)

  -- id the MAVLink version
  local magic = string.unpack("<B", message, 3)
  if (magic == 0xFE) then -- mavlink 1
    result.protocol_version = 1
  elseif (magic == 0XFD) then --mavlink 2
    result.protocol_version = 2
  else
    error("Invalid magic byte")
  end

  -- fetch payload length
  result.payload_length = string.unpack("<B", message, 4)

  -- fetch the incompat/compat flags
  result.incompat_flags, result.compat_flags = string.unpack("<BB", message, 5)
  if result.protocol_version == 2 and (result.incompat_flags & 0xF8) ~= 0 then
    return nil
  end

  result.seq, result.sysid, result.compid = string.unpack("<BBB", message, 7)
  result.msgid = string.unpack("<I3", message, 10)
  return result, 13
end

-- generate the x25crc for a given buffer
---@param buffer string -- buffer to crc
---@return integer -- resulting crc 0 to 0xFFFF
function mavlink_msgs.generateCRC(buffer)
  -- generate the x25crc for a given buffer.
  local crc = 0xFFFF
  for i = 1, #buffer do
      local tmp = string.byte(buffer, i, i) ~ (crc & 0xFF)
      tmp = (tmp ~ (tmp << 4)) & 0xFF
      crc = (crc >> 8) ~ (tmp << 8) ~ (tmp << 3) ~ (tmp >> 4)
      crc = crc & 0xFFFF
  end
  return crc
end

-- map the fields of a payload out into result, the payload starting at offset in message
local function unpack_fields(message_map, message, offset, result)
  for _,v in ipairs(message_map.fields) do
    if v[3] then
      result[v[1]] = {}
      for j=1,v[3] do
        result[v[1]][j], offset = string.unpack(v[2], message, offset)
      end
    else
      result[v[1]], offset = string.unpack(v[2], message, offset)
      if string.sub(v[2],2,2) == 'c' then
        -- Got string, unpack includes 0 values to the set length
        -- this is annoying, so remove them
        result[v[1]] = string.gsub(result[v[1]], string.char(0), "")
      end
    end
  end
end

---DEPRECATED, use decode_payload with mavlink:receive_message
---Note that this does not parse the serial data, it parses the 8 bit system ID C structure
---`mavlink_message_t` passed in by mavlink:receive_chan as a string
---@param message any -- encoded message
---@param msg_map table -- table containing message objects with keys of the message ID
---@return table|nil -- a table representing the contents of the message, or nill if decode failed
function mavlink_msgs.decode(message, msg_map)
  local result, payload_ofs = mavlink_msgs.decode_header(message)
  if not result then return nil end
  local message_map = require("MAVLink/mavlink_msg_" .. msg_map[result.msgid])
  if not message_map then
    -- we don't know how to decode this message, bail on it
    return nil
  end

  -- If we have a crc extra for this message then check it
  -- This ensures compatibility with message definitions generated before the crc check was added
  if message_map.crc_extra then
    -- crc of payload and header values
    local crc_buffer
    if result.protocol_version == 2 then
      -- the structure matches the wire header directly
      crc_buffer = string.sub(message, 4, 12 + result.payload_length)

    else
      -- V1 does not include all fields on the wire
      crc_buffer = string.char(result.payload_length)
      crc_buffer = crc_buffer .. string.char(result.seq)
      crc_buffer = crc_buffer .. string.char(result.sysid)
      crc_buffer = crc_buffer .. string.char(result.compid)
      crc_buffer = crc_buffer .. string.char(result.msgid)
      if result.payload_length > 0 then
        crc_buffer = crc_buffer .. string.sub(message, payload_ofs, payload_ofs - 1 + result.payload_length)
      end

    end

    local crc = mavlink_msgs.generateCRC(crc_buffer .. string.char(message_map.crc_extra))

    if crc ~= result.checksum then
      -- crc failed
      return nil
    end
  end

  unpack_fields(message_map, message, payload_ofs, result)

  return result
end

---Decode a message returned by mavlink:receive_message(). The header table and
---the payload bytes are the MAVLink wire format, so this does not depend on the
---layout of any structure in the firmware, and supports the full 32 bit system IDs.
---@param header table -- header returned by mavlink:receive_message()
---@param payload string -- payload returned by mavlink:receive_message()
---@param msg_map table -- table containing message names with keys of the message ID
---@return table|nil -- a table representing the contents of the message, or nil if decode failed
function mavlink_msgs.decode_payload(header, payload, msg_map)
  local name = msg_map[header.msgid]
  if not name then return nil end
  local message_map = require("MAVLink/mavlink_msg_" .. name)
  if not message_map then
    -- we don't know how to decode this message, bail on it
    return nil
  end

  local result = {}
  result.checksum = header.checksum
  result.incompat_flags = header.incompat_flags
  result.compat_flags = header.compat_flags
  result.seq = header.seq
  result.compid = header.compid
  result.msgid = header.msgid
  -- Lua integers are signed 32 bit, system IDs of 2^31 and above are returned as negative
  -- integers with the same bits. header.sysid is a uint32_t userdata with the exact value.
  result.sysid = header.sysid:toint()
  if header.target_sysid then
    result.target_sysid = header.target_sysid:toint()
  end
  result.signature = header.signature
  result.payload_length = #payload
  if header.magic == 0xFE then
    result.protocol_version = 1
  elseif header.magic == 0xFD then
    result.protocol_version = 2
    if (header.incompat_flags & 0xF8) ~= 0 then
      return nil
    end
  else
    error("Invalid magic byte")
  end

  -- The firmware cannot check the CRC of messages it was not built with, so check it here
  if message_map.crc_extra then
    local crc_buffer
    if result.protocol_version == 2 then
      -- the wire header, the system ID is 1 byte unless MAVLINK_IFLAG_SYSID32 is set
      crc_buffer = string.pack("<BBBB", #payload, header.incompat_flags, header.compat_flags, header.seq)
      if (header.incompat_flags & 0x02) ~= 0 then
        crc_buffer = crc_buffer .. string.pack("<I4", header.sysid:toint())
      else
        crc_buffer = crc_buffer .. string.pack("<B", header.sysid:toint())
      end
      crc_buffer = crc_buffer .. string.pack("<BI3", header.compid, header.msgid)
      if (header.incompat_flags & 0x04) ~= 0 then
        crc_buffer = crc_buffer .. string.pack("<I4", header.target_sysid:toint())
      end
    else
      -- V1 does not include all fields on the wire
      crc_buffer = string.pack("<BBBBB", #payload, header.seq, header.sysid:toint(), header.compid, header.msgid)
    end
    crc_buffer = crc_buffer .. payload
    if mavlink_msgs.generateCRC(crc_buffer .. string.char(message_map.crc_extra)) ~= header.checksum then
      -- crc failed
      return nil
    end
  end

  -- MAVLink 2 drops trailing zero bytes from the payload, put them back
  unpack_fields(message_map, payload .. string.rep("\0", 255 - #payload), 1, result)

  return result
end

---Encode the payload section of a given message
---Extension fields which are not set are sent as zero (an empty string for
---char arrays); any other field which is not set raises an error
---@param msgname string -- name of message to encode
---@param message table -- table containing key value pairs representing the data fields in the message
---@return integer -- message id
---@return string -- encoded payload
function mavlink_msgs.encode(msgname, message)
  local message_map = require("MAVLink/mavlink_msg_" .. msgname)
  if not message_map then
    -- we don't know how to encode this message, bail on it
    error("Unknown MAVLink message " .. msgname)
  end

  local packString = "<"
  local packedTable = {}
  local packedIndex = 1
  for i,v in ipairs(message_map.fields) do
    local value = message[v[1]]
    -- an extension field may be unset, e.g. because it was added after the
    -- script was written
    if value == nil and not (message_map.extensions_start and i > message_map.extensions_start) then
      error("Missing field " .. v[1] .. " in MAVLink message " .. msgname)
    end
    if v[3] then
      packString = (packString .. string.rep(string.sub(v[2], 2), v[3]))
      local array = value or {}
      for j = 1, v[3] do
        packedTable[packedIndex] = array[j]
        if packedTable[packedIndex] == nil then
          packedTable[packedIndex] = 0
        end
        packedIndex = packedIndex + 1
      end
    else
      packString = (packString .. string.sub(v[2], 2))
      if value == nil then
        if string.sub(v[2], 2, 2) == 'c' then
          value = ""
        else
          value = 0
        end
      end
      packedTable[packedIndex] = value
      packedIndex = packedIndex + 1
    end
  end
  return message_map.id, string.pack(packString, table.unpack(packedTable))
end

return mavlink_msgs
