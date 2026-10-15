package com.indoordrone.vio;

import java.io.DataOutputStream;
import java.net.ServerSocket;
import java.net.Socket;
import java.util.concurrent.CopyOnWriteArrayList;

/** TCP server for camera previews. Message: 1 byte type ('B' back / 'F' front), 4-byte big-endian length, JPEG bytes. */
public class FrameServer {
    private final int port;
    private final CopyOnWriteArrayList<DataOutputStream> clients = new CopyOnWriteArrayList<>();
    private ServerSocket ss;
    private volatile boolean run;

    public FrameServer(int port) { this.port = port; }

    public boolean hasClients() { return !clients.isEmpty(); }

    public void start() {
        run = true;
        new Thread(() -> {
            try {
                ss = new ServerSocket(port);
                while (run) {
                    Socket s = ss.accept();
                    s.setTcpNoDelay(true);
                    clients.add(new DataOutputStream(s.getOutputStream()));
                }
            } catch (Exception ignored) { }
        }, "frame-server").start();
    }

    public void send(char type, byte[] jpg) {
        for (DataOutputStream o : clients) {
            try {
                synchronized (o) { o.writeByte(type); o.writeInt(jpg.length); o.write(jpg); o.flush(); }
            } catch (Exception e) { clients.remove(o); }
        }
    }

    public void stop() {
        run = false;
        try { if (ss != null) ss.close(); } catch (Exception ignored) { }
    }
}
