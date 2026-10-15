package com.indoordrone.vio;

import java.io.OutputStream;
import java.net.ServerSocket;
import java.net.Socket;
import java.util.concurrent.CopyOnWriteArrayList;

/** Tiny TCP server: every connected client gets each pose line. Line: ts_ns,state,x,y,z,qx,qy,qz,qw,yaw_deg */
public class PoseServer {
    private final int port;
    private final CopyOnWriteArrayList<OutputStream> clients = new CopyOnWriteArrayList<>();
    private ServerSocket ss;
    private volatile boolean run;

    public PoseServer(int port) { this.port = port; }

    public void start() {
        run = true;
        new Thread(() -> {
            try {
                ss = new ServerSocket(port);
                while (run) {
                    Socket s = ss.accept();
                    s.setTcpNoDelay(true);
                    clients.add(s.getOutputStream());
                }
            } catch (Exception ignored) { }
        }, "pose-server").start();
    }

    public void send(String line) {
        if (clients.isEmpty()) return;
        byte[] b = line.getBytes();
        for (OutputStream o : clients) {
            try { o.write(b); o.flush(); } catch (Exception e) { clients.remove(o); }
        }
    }

    public void stop() {
        run = false;
        try { if (ss != null) ss.close(); } catch (Exception ignored) { }
    }
}
