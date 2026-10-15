package com.indoordrone.vio;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.ServerSocket;
import java.net.Socket;
import java.util.concurrent.CopyOnWriteArrayList;

/**
 * Tiny TCP server: every connected client gets each pose line
 * (ts_ns,state,x,y,z,qx,qy,qz,qw,yaw_deg,...), and may send command lines back ("CMD name value").
 */
public class PoseServer {
    public interface Listener { void onCommand(String name, String value); }

    private final int port;
    private final CopyOnWriteArrayList<OutputStream> clients = new CopyOnWriteArrayList<>();
    private ServerSocket ss;
    private volatile boolean run;
    private volatile Listener listener;

    public PoseServer(int port) { this.port = port; }

    public void setListener(Listener l) { listener = l; }

    public void start() {
        run = true;
        new Thread(() -> {
            try {
                ss = new ServerSocket(port);
                while (run) {
                    Socket s = ss.accept();
                    s.setTcpNoDelay(true);
                    clients.add(s.getOutputStream());
                    new Thread(() -> readCommands(s), "pose-cmd").start();
                }
            } catch (Exception ignored) { }
        }, "pose-server").start();
    }

    private void readCommands(Socket s) {
        try (BufferedReader r = new BufferedReader(new InputStreamReader(s.getInputStream()))) {
            String line;
            while ((line = r.readLine()) != null) {
                String[] p = line.trim().split(" ");
                Listener l = listener;
                if (p.length >= 2 && p[0].equals("CMD") && l != null) l.onCommand(p[1], p.length > 2 ? p[2] : "");
            }
        } catch (Exception ignored) { }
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
