import socket,sys
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.settimeout(2)
s.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, b'enxc8a362edce63')
s.sendto(sys.argv[1].encode(),("169.254.3.29",7779)); print(s.recv(500).decode().strip())
