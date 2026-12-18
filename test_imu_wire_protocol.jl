using Test
include(joinpath(@__DIR__, "imu_wire_protocol.jl"))
const WireProtocol = IMUWireProtocol

function fixture(; id=1, sequence=0x12340a0d, stamp=0xfffffff0,
                 q=Float32[0.5, -0.5, 0.5, -0.5])
    io = IOBuffer()
    write(io, UInt8[0xa5, 0x5a, 1, 1, 25, id])
    write(io, htol(UInt32(sequence)), htol(UInt32(stamp)))
    for value in q
        write(io, htol(reinterpret(UInt32, Float32(value))))
    end
    bytes = take!(io)
    crc = WireProtocol.crc16(bytes[3:end])
    append!(bytes, [UInt8(crc & 0xff), UInt8(crc >> 8)])
    bytes
end

# Load the actual transport definitions without loading the plotting stack or
# opening a port. Only LibSerialPort's byte source is replaced with a fake.
module TransportHarness
using LinearAlgebra: norm
include(joinpath(@__DIR__, "imu_wire_protocol.jl"))
module LibSerialPort
mutable struct FakePort
    chunks::Vector{Vector{UInt8}}
end
nonblocking_read(sp::FakePort) = isempty(sp.chunks) ? UInt8[] : popfirst!(sp.chunks)
end
source = read(joinpath(@__DIR__, "Lumimoon-Tech-RobotDuck-main", "dual_imu_feetech_test.jl"), String)
start = first(findfirst("const ESP32_USB_BAUD", source))
finish = first(findfirst("# 四元数顺序", source))
include_string(@__MODULE__, source[start:prevind(source, finish)], "actual_serial_functions.jl")
end

@testset "existing serial API with binary input" begin
    h = TransportHarness
    port(chunks...) = h.LibSerialPort.FakePort(Vector{UInt8}[collect(c) for c in chunks])
    reset() = h.drain_serial!(port())
    reset()
    sp = port(vcat(fixture(), codeunits("ACK,P,1,100,20.00,SENT\n"), fixture(id=2)))
    ack = h.wait_line!(sp, line -> startswith(line, "ACK,P,"); timeout=1.0)
    @test ack == "ACK,P,1,100,20.00,SENT"
    @test length(h.PENDING_IMU) == 2
    @test isempty(h.PENDING_LINES)

    # A fresh call consumes a new pair, not the cached samples just decoded
    # while waiting for ACK. Unsigned timestamp wrap must remain supported.
    sp = port(UInt8[], fixture(sequence=2, stamp=0xfffffff0),
              vcat(codeunits("POS,1,123\n"), fixture(id=2, sequence=3, stamp=0x10)))
    pair = h.fresh_imu_pair!(sp; timeout=1.0)
    @test pair.imu1_sequence == 2 && pair.imu2_sequence == 3
    @test pair.skew_us == 32
    @test pair.imu1 == [0.5, -0.5, 0.5, -0.5]
    @test pair.imu1_raw_q == pair.imu1
    @test pair.imu2_reported_norm == 1
    @test h.wait_line!(port(), x -> startswith(x, "POS,"); timeout=1.0) == "POS,1,123"

    reset()
    sp = port(UInt8[], fixture(stamp=100, sequence=1),
              fixture(id=2, stamp=10000), fixture(stamp=10000, sequence=2))
    pair = h.fresh_imu_pair!(sp; timeout=1.0)
    @test pair.skew_us == 0 && pair.imu1_sequence == 2

    reset()
    bad = fixture(); bad[15] ⊻= 0x01
    @test_throws ErrorException h.fresh_imu_pair!(port(UInt8[], bad); timeout=0.02)
    # Single-IMU calibration entry uses the same binary decoder.
    @test h.fresh_imu!(port(UInt8[], fixture(id=2)), 2; timeout=1.0) == [0.5, -0.5, 0.5, -0.5]
    legacy = codeunits("IMU,1,42,99,0.5,-0.5,0.5,-0.5,1.0\n")
    @test h.fresh_imu!(port(UInt8[], legacy), 1; timeout=1.0) == [0.5, -0.5, 0.5, -0.5]
    reset()
    result = redirect_stdout(devnull) do
        h.read_imu_pair!(port(vcat(fixture(), fixture(id=2))); seconds=0.05)
    end
    @test sort!(collect(keys(result))) == [1, 2]
    @test result[2].quaternion == [0.5, -0.5, 0.5, -0.5]
    @test result[1].sequence == 0x12340a0d
    reset()
    @test isempty(h.PENDING_IMU) && isempty(h.PENDING_LINES) && isempty(h.RX_BUFFER)
end

@testset "binary IMU framing and mixed command replies" begin
    @test WireProtocol.crc16(codeunits("123456789")) == 0x29b1
    packet = fixture()
    @test length(packet) == 32
    expected_q = [0.5, -0.5, 0.5, -0.5]
    for split_at in 0:32
        buffer = UInt8[]
        first, text1 = WireProtocol.decode!(buffer, packet[1:split_at])
        second, text2 = WireProtocol.decode!(buffer, packet[split_at+1:end])
        r = merge(first, second)[1]
        @test r.raw_q == expected_q
        @test r.sequence == 0x12340a0d  # CR/LF are legal inside binary fields
        @test r.timestamp_us == 0xfffffff0
        @test r.q == expected_q
        @test isempty(buffer) && isempty(text1) && isempty(text2)
    end

    # Chunk boundaries can split frames or ASCII replies at any byte.
    stream = vcat(codeunits("PONG\n"), packet, codeunits("ACK,P,1,100,20.00,SENT\n"),
                  fixture(id=2), codeunits("ERR,SERVO_TIMEOUT,1\n"))
    for chunksize in (1, 2, 7, 31, 32, 33, 512)
        buffer = UInt8[]
        all_records = Dict{Int,NamedTuple}()
        messages = String[]
        for i in 1:chunksize:length(stream)
            r, m = WireProtocol.decode!(buffer, stream[i:min(i+chunksize-1, end)])
            merge!(all_records, r)
            append!(messages, m)
        end
        @test sort!(collect(keys(all_records))) == [1, 2]
        @test messages == ["PONG", "ACK,P,1,100,20.00,SENT", "ERR,SERVO_TIMEOUT,1"]
        @test isempty(buffer)
    end

    # Payload may contain the magic bytes as well as CR/LF.
    q = [reinterpret(Float32, UInt32(0x3f5aa50a)), 0f0, 0f0, 0.5f0]
    r, m = WireProtocol.decode!(UInt8[], fixture(q=q))
    @test r[1].raw_q == Float64.(q)
    @test isempty(m)

    for byte_index in 1:32
        corrupt = copy(packet)
        corrupt[byte_index] ⊻= 0x40
        r, _ = WireProtocol.decode!(UInt8[], vcat(corrupt, fixture(id=2)))
        @test !haskey(r, 1)
        @test haskey(r, 2)
    end
    for missing in 1:32
        truncated = copy(packet)
        deleteat!(truncated, missing)
        r, _ = WireProtocol.decode!(UInt8[], vcat(truncated, fixture(id=2)))
        @test !haskey(r, 1)
        @test haskey(r, 2)
    end
    for invalid in (fixture(id=3), fixture(q=fill(0f0, 4)),
                    fixture(q=Float32[NaN, 0, 0, 1]))
        r, _ = WireProtocol.decode!(UInt8[], invalid)
        @test isempty(r)
    end
    r, _ = WireProtocol.decode!(UInt8[], vcat(fixture(sequence=typemax(UInt32)),
                                            fixture(sequence=0)))
    @test r[1].sequence == 0  # arrival order, including sequence wrap

    legacy = "IMU,1,42,99,0.5,-0.5,0.5,-0.5,1.0\r\n"
    r, messages = WireProtocol.decode!(UInt8[], vcat(codeunits(legacy), fixture(id=2)))
    @test r[1].q == expected_q && r[1].sequence == 42
    @test r[2].q == expected_q
    @test isempty(messages)
    buffer = UInt8[]
    WireProtocol.decode!(buffer, fill(0x41, 10000))
    @test isempty(buffer)
    WireProtocol.decode!(buffer, [0xa5])
    @test buffer == [0xa5]
    r, _ = WireProtocol.decode!(buffer, packet[2:end])
    @test r[1].raw_q == expected_q
end

@testset "actual firmware encoder agrees with Julia decoder" begin
    compiler = Sys.which("g++")
    if compiler === nothing
        @test_skip false # requires a native C++ compiler, no hardware
    else
        source = read(joinpath(@__DIR__, "Lumimoon-Tech-RobotDuck-main",
            "esp32_dual_imu_feetech_bridge", "esp32_dual_imu_feetech_bridge.ino"), String)
        start = first(findfirst("uint16_t imuCrc16(", source))
        finish = first(findfirst("void sampleAndPrint(", source))
        encoder = source[start:prevind(source, finish)]
        mktempdir() do dir
            cpp = joinpath(dir, "encoder.cpp")
            exe = joinpath(dir, Sys.iswindows() ? "encoder.exe" : "encoder")
            write(cpp, """
                #include <cstdint>
                #include <cstddef>
                #include <cstring>
                #include <cstdio>
                $encoder
                int main() {
                  const float q[4] = {0.5f, -0.5f, 0.5f, -0.5f};
                  uint8_t frame[32];
                  encodeImuFrame(frame, 1, 0x12340A0D, 0xFFFFFFF0, q);
                  for (unsigned i=0; i<32; ++i) printf("%02x", frame[i]);
                }
                """)
            run(`$compiler -std=c++11 -Wall -Wextra -Werror $cpp -o $exe`)
            bytes = hex2bytes(strip(read(`$exe`, String)))
            @test bytes == fixture()
            r, _ = WireProtocol.decode!(UInt8[], bytes)
            @test r[1].raw_q == [0.5, -0.5, 0.5, -0.5]
        end
    end
end
