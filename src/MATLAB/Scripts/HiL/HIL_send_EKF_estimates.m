function HIL_send_EKF_estimates(s, payloadToSend, seq)

SOF = uint8(0xAA);
TYPE = uint8(0x01);    % ekf packet

payload = single(payloadToSend(:));
payload_bytes = typecast(payload, 'uint8');
len = uint8(length(payload_bytes));

header = [SOF; TYPE; uint8(seq); len];
packet_wo_crc = [header; payload_bytes(:)];

crc = uint8(mod(sum(uint16(packet_wo_crc)), 256));

packet = [packet_wo_crc; crc];

write(s, packet, "uint8");

end