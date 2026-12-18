"""Mixed binary IMU / ASCII command stream. No serial or plotting dependencies."""
module IMUWireProtocol

const FRAME_SIZE = 32
# A5 5A | version=1 | type=1 | payload length=25 | id:u8 |
# sequence:u32 | timestamp_us:u32 | qw,qx,qy,qz:f32 | CRC16:u16
# All multibyte values are little endian. CRC16/CCITT-FALSE covers bytes 3:30.

function crc16(bytes)
    crc = UInt16(0xffff)
    for byte in bytes
        crc ⊻= UInt16(byte) << 8
        for _ in 1:8
            crc = (crc & 0x8000) != 0 ? (crc << 1) ⊻ 0x1021 : crc << 1
        end
    end
    crc
end

u32le(bytes, i) = UInt32(bytes[i]) | (UInt32(bytes[i+1]) << 8) |
    (UInt32(bytes[i+2]) << 16) | (UInt32(bytes[i+3]) << 24)
f32le(bytes, i) = Float64(reinterpret(Float32, u32le(bytes, i)))

function record(id, sequence, timestamp_us, raw_q, reported_norm)
    n = sqrt(sum(abs2, raw_q))
    id in (1, 2) && all(isfinite, raw_q) && isfinite(reported_norm) &&
        0.5 <= n <= 1.5 || return nothing
    (; id=Int(id), sequence=UInt32(sequence), timestamp_us=UInt32(timestamp_us),
       raw_q, q=raw_q ./ n, reported_norm=Float64(reported_norm))
end

function ascii_record(line)
    fields = split(line, ',')
    length(fields) == 9 && fields[1] == "IMU" || return nothing
    try
        record(parse(Int, fields[2]), parse(UInt32, fields[3]),
               parse(UInt32, fields[4]), parse.(Float64, fields[5:8]),
               parse(Float64, fields[9]))
    catch
        nothing
    end
end

"""Consume complete frames, preserving partial packets. Return latest per ID and text replies.

Binary payload is never scanned for newlines. Corrupt frames are discarded and
the decoder searches for the next frame header. Storage is bounded when noise
or an incomplete text line arrives. ASCII IMU input supports older firmware.
"""
function decode!(buffer::Vector{UInt8}, bytes)
    append!(buffer, bytes)
    records = Dict{Int,NamedTuple}()
    messages = String[]
    cursor = 1
    while cursor <= length(buffer)
        remaining = length(buffer) - cursor + 1
        if buffer[cursor] == 0xa5
            remaining < 2 && break
            if buffer[cursor+1] != 0x5a
                cursor += 1
                continue
            end
            remaining < 5 && break
            if buffer[cursor+2] != 1 || buffer[cursor+3] != 1 || buffer[cursor+4] != 25
                cursor += 1
                continue
            end
            remaining < FRAME_SIZE && break
            expected = UInt16(buffer[cursor+30]) | (UInt16(buffer[cursor+31]) << 8)
            if crc16(@view buffer[cursor+2:cursor+29]) != expected
                cursor += 1
                continue
            end
            raw_q = [f32le(buffer, cursor+14+4*k) for k in 0:3]
            r = record(buffer[cursor+5], u32le(buffer, cursor+6),
                       u32le(buffer, cursor+10), raw_q, sqrt(sum(abs2, raw_q)))
            r === nothing || (records[r.id] = r)
            cursor += FRAME_SIZE
        else
            boundary = findnext(b -> b == 0xa5 || b == 0x0a, buffer, cursor)
            if boundary === nothing
                # Text replies are short. Bound noise without losing a partial header.
                remaining > 1024 && (cursor = length(buffer) + 1)
                break
            elseif buffer[boundary] == 0xa5
                cursor = boundary  # discard noise/truncated text before a frame
            else
                fragment = @view buffer[cursor:boundary-1]
                if all(b -> b == 0x0d || b == 0x09 || 0x20 <= b <= 0x7e, fragment)
                    line = strip(String(copy(fragment)))
                    if startswith(line, "IMU,")
                        r = ascii_record(line)
                        r === nothing || (records[r.id] = r)
                    elseif !isempty(line)
                        push!(messages, line)
                    end
                end
                cursor = boundary + 1
            end
        end
    end
    cursor > 1 && deleteat!(buffer, 1:cursor-1)
    records, messages
end

end
