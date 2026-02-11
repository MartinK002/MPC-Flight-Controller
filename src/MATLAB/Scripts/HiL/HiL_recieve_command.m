function [u, isValid] = HiL_recieve_command(s, expectedSeq)

u = zeros(4,1);
isValid = false;

% SOF+TYPE+SEQ+LEN+4 floats+CRC
MIN_PACKET = 1 + 1 + 1 + 1 + 4*4 + 1;

if s.NumBytesAvailable < MIN_PACKET
    return;
end

data = read(s, s.NumBytesAvailable, "uint8");


idx = find(data == 0xAA, 1);
if isempty(idx) || length(data) < idx + MIN_PACKET - 1
    return;
end

pkt = data(idx:end);

TYPE = pkt(2);
SEQ = pkt(3);
LEN = pkt(4);

if TYPE ~= 2 || SEQ ~= expectedSeq
    return;
end

payload = pkt(5:4+LEN);
crc_rx = pkt(5+LEN);

crc_calc = uint8(mod(sum(pkt(1:4+LEN)), 256));
if crc_rx ~= crc_calc
    return;
end

u = typecast(uint8(payload), 'single');
isValid = true;
end