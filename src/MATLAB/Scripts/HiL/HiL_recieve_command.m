function [u, isValid] = HiL_recieve_command(s, expectedSeq)

persistent rxBuffer
if isempty(rxBuffer)
    rxBuffer = uint8([]);
end

u = zeros(4,1,'single');
isValid = false;

CMD_TYPE = uint8(0x02);
SOF = uint8(0xAA);
EXPECTED_LEN = uint8(16); % 4 floats

% Append new data
if s.NumBytesAvailable > 0
    rxBuffer = [rxBuffer; read(s, s.NumBytesAvailable, "uint8")];
end

MIN_PACKET = 1 + 1 + 1 + 1 + EXPECTED_LEN + 1;

while length(rxBuffer) >= MIN_PACKET

    idx = find(rxBuffer == SOF, 1);

    if isempty(idx)
        rxBuffer = uint8([]);
        return;
    end

    if idx > 1
        rxBuffer = rxBuffer(idx:end);
    end

    if length(rxBuffer) < MIN_PACKET
        return;
    end

    TYPE = rxBuffer(2);
    SEQ  = rxBuffer(3);
    LEN  = rxBuffer(4);

    if LEN ~= EXPECTED_LEN
        rxBuffer = rxBuffer(2:end);
        continue;
    end

    if length(rxBuffer) < 4 + LEN + 1
        return;
    end

    pkt = rxBuffer(1:4+LEN+1);

    crc_calc = uint8(mod(sum(uint16(pkt(1:end-1))),256));
    crc_rx   = pkt(end);

    if TYPE == CMD_TYPE && SEQ == expectedSeq && crc_rx == crc_calc
        payload = pkt(5:4+LEN);
        u = typecast(uint8(payload), 'single');
        isValid = true;
    end

    rxBuffer = rxBuffer(4+LEN+2:end);
end
