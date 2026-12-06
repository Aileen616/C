package cn.aileen.h7remote;

import java.io.Closeable;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** JDY-31 会话。串口读写在后台进行，界面只提交按键状态和配置。 */
final class ControlSession implements Runnable, Closeable {
    interface Link extends Closeable {
        void connect() throws IOException;
        InputStream input() throws IOException;
        OutputStream output() throws IOException;
    }
    interface Listener { void event(String kind, String value); }
    private enum Reply { NONE, PONG, STATUS, CONFIG, STOP, ENCODERS, ARM_ACTION, ARM_STATUS }

    private static final int RENEW_MS = 90;
    private static final int TOUCH_TIMEOUT_MS = 200;
    private static final long UINT32_MAX = 0xffff_ffffL;
    private static final Pattern STATE = Pattern.compile(
            "KEYS MOTOR=3 ACTIVE=([01]) FAULT=([01]) EPOCH=([0-9]+) SEQ=([0-9]+)"
            + " KEY=([0-9]+) LEVEL=([0-3]) CFG=([01]) MASK=([0-9]+) INV=([0-9]+)");
    private static final Pattern ENC = Pattern.compile(
            "ENC LF=([0-9]+) LB=([0-9]+) RF=([0-9]+) RB=([0-9]+)");

    private static final Pattern ARM = Pattern.compile("ARM ([01]) ([01]) ([01]) (\\d+) (\\d+) (\\d+) (\\d+)");
    private boolean armSupported, armMoving;
    private String armCommand;
    private long armPollAt;

    private final Link link;
    private final Listener listener;
    private final ArrayBlockingQueue<byte[]> received = new ArrayBlockingQueue<>(16);
    private final StringBuilder line = new StringBuilder();
    private volatile boolean closed;
    private volatile long ioDeadline;
    private volatile IOException readError;
    private volatile boolean timedOut;
    private Reply expected = Reply.NONE;
    private long replyDeadline, statusAt, frameAt, epoch, sequence, stopEpoch, touchAt;
    private boolean identified, configuring, applied, stopRequested, stopping, encoderRequested, disconnecting;
    private int mask, invert, requestedMask, requestedInvert, direction, level;

    ControlSession(Link link, Listener listener) {
        this.link = link;
        this.listener = listener;
    }

    private static long now() { return System.nanoTime() / 1_000_000L; }

    private boolean armBusy() {
        return armCommand != null || expected == Reply.ARM_ACTION || armMoving;
    }

    // axis=-1 为显式回位，0～3 分别为云台、肩、肘、夹爪。
    synchronized boolean arm(int axis, int angle) {
        if (!identified || !armSupported || epoch == 0 || closed || disconnecting || stopping ||
                stopRequested || configuring || direction != 0 || armCommand != null || expected == Reply.ARM_ACTION)
            return false;
        if (axis == -1) armCommand = "arm home " + epoch;
        else if (axis >= 0 && axis < 4 && angle >= 0 && angle <= 180)
            armCommand = "arm set " + epoch + " " + axis + " " + angle;
        else return false;
        return true;
    }

    synchronized boolean configure(int mask, int invert) {
        if (!identified || armBusy() || disconnecting || configuring || stopping || stopRequested || direction != 0 ||
                mask < 1 || mask > 15 || invert < 0 || invert > 15) return false;
        configuring = true;
        applied = false;
        requestedMask = mask;
        requestedInvert = invert;
        return true;
    }

    synchronized boolean begin(int direction, int level) {
        if (!applied || armBusy() || closed || disconnecting || stopRequested || stopping || configuring ||
                this.direction != 0 || direction < 1 || direction > 10 || level < 1 || level > 3) {
            return false;
        }
        this.direction = direction;
        this.level = level;
        sequence = 0;
        frameAt = 0;
        touch();
        return true;
    }

    synchronized void touch() {
        if (direction != 0) touchAt = now();
    }

    synchronized void stop() {
        armCommand = null;
        armPollAt = 0;
        direction = 0;
        if (identified && !stopping) stopRequested = true;
    }

    synchronized boolean readEncoders() {
        if (!identified || disconnecting || encoderRequested || expected == Reply.ENCODERS ||
                direction != 0 || stopping || stopRequested) return false;
        encoderRequested = true;
        return true;
    }

    synchronized void disconnect() {
        disconnecting = true;
        direction = 0;
        if (!identified) {
            // 握手未完成时没有可运行的按键，直接取消连接。
            close();
        }
    }

    @Override public void close() {
        if (closed) return;
        closed = true;
        try { link.close(); } catch (IOException ignored) { }
    }

    private String request(Reply reply, String command, long time) {
        expected = reply;
        replyDeadline = time + 1700;
        return command + "\n";
    }

    private synchronized String next(long time) throws IOException {
        if (disconnecting) return "~";
        if (stopRequested || (direction != 0 && time - touchAt >= TOUCH_TIMEOUT_MS)) {
            direction = 0;
            stopRequested = false;
            stopping = true;
            stopEpoch = epoch;
            listener.event("phase", "stopping");
            return "~";
        }
        if (expected != Reply.NONE && time >= replyDeadline) throw new IOException("小车应答超时");
        if (expected == Reply.NONE && stopping) return request(Reply.STOP, "status", time);
        if (expected == Reply.NONE && configuring) {
            return request(Reply.CONFIG, "cfg " + requestedMask + " " + requestedInvert, time);
        }
        if (direction != 0 && time >= frameAt) {
            if (sequence == UINT32_MAX) { stop(); return null; }
            frameAt = time + RENEW_MS;
            return "key " + epoch + " " + (++sequence) + " " + direction + " " + level + "\n";
        }
        if (expected == Reply.NONE && encoderRequested && direction == 0) {
            encoderRequested = false;
            return request(Reply.ENCODERS, "enc", time);
        }
        if (expected == Reply.NONE && armCommand != null) {
            String command = armCommand;
            armCommand = null;
            return request(Reply.ARM_ACTION, command, time);
        }
        if (identified && armSupported && expected == Reply.NONE && epoch != 0 && direction == 0 &&
                time >= armPollAt) return request(Reply.ARM_STATUS, "arm?", time);
        if (identified && expected == Reply.NONE && time >= statusAt) {
            return request(Reply.STATUS, "status", time);
        }
        return null;
    }

    private static long uint(String text) throws IOException {
        try {
            long n = Long.parseLong(text);
            if (n >= 0 && n <= UINT32_MAX) return n;
        } catch (NumberFormatException ignored) { }
        throw new IOException("小车返回的数据超出范围");
    }

    private synchronized void receive(String text) throws IOException {
        if (text.isEmpty() || text.startsWith("+")) return; // JDY-31 连接提示。
        if (!identified) {
            if (text.startsWith("REJECTED MOTOR=")) return;
            if (text.equals("ARM CAP=1")) {
                armSupported = true;
                return;
            }
            if (expected != Reply.PONG || !text.equals("PONG JDY31 MOTOR=3")) {
                throw new IOException("固件协议不匹配，请使用支持 MOTOR=3 的小车固件");
            }
            identified = true;
            expected = Reply.NONE;
            listener.event("identified", armSupported ? "arm" : "");
            return;
        }
        if (expected == Reply.ARM_ACTION || expected == Reply.ARM_STATUS) {
            Matcher arm = ARM.matcher(text);
            if (!arm.matches()) throw new IOException("机械臂回读格式错误");
            StringBuilder values = new StringBuilder(arm.group(2)).append(',').append(arm.group(3));
            for (int i = 4; i <= 7; ++i) {
                long angle = uint(arm.group(i));
                if (angle > 180) throw new IOException("机械臂角度超出范围");
                values.append(',').append(angle);
            }
            armMoving = arm.group(3).equals("1");
            armPollAt = now() + 350;
            boolean action = expected == Reply.ARM_ACTION;
            expected = Reply.NONE;
            listener.event(action ? "armAck" : "armState", values.toString());
            if (action && arm.group(1).equals("0"))
                listener.event("notice", "机械臂指令被拒绝，请确认底盘已停稳并已回位。");
            return;
        }
        if (expected == Reply.ENCODERS) {
            Matcher encoders = ENC.matcher(text);
            if (!encoders.matches()) {
                if (text.equals("REJECTED MOTOR=3")) {
                    expected = Reply.NONE;
                    listener.event("encoderError", "当前固件没有编码器查询指令。");
                    stop();
                    return;
                }
                throw new IOException("无法识别编码器回读");
            }
            StringBuilder data = new StringBuilder();
            for (int i = 1; i <= 4; ++i) {
                long count = uint(encoders.group(i));
                if (i > 1) data.append(',');
                data.append(count);
            }
            expected = Reply.NONE;
            listener.event("encoders", data.toString());
            return;
        }
        Matcher state = STATE.matcher(text);
        if (expected == Reply.NONE || !state.matches()) throw new IOException("无法识别小车状态");
        Reply reply = expected;
        expected = Reply.NONE;
        statusAt = now() + 500;
        boolean active = state.group(1).equals("1"), fault = state.group(2).equals("1");
        long deviceEpoch = uint(state.group(3)), acceptedSeq = uint(state.group(4));
        long deviceKey = uint(state.group(5)), deviceLevel = uint(state.group(6));
        boolean configured = state.group(7).equals("1");
        long deviceMask = uint(state.group(8)), deviceInvert = uint(state.group(9));
        if (deviceEpoch == 0 || deviceMask > 15 || deviceInvert > 15 || deviceKey > 10 ||
                (active && (fault || !configured || acceptedSeq == 0 || deviceKey == 0 || deviceLevel == 0))) {
            throw new IOException("小车状态异常");
        }
        if (reply == Reply.CONFIG) {
            configuring = false;
            if (!configured || active || deviceMask != requestedMask || deviceInvert != requestedInvert ||
                    deviceEpoch == epoch) throw new IOException("轮组配置回读不一致");
            mask = requestedMask;
            invert = requestedInvert;
            applied = true;
        }
        if (applied && (!configured || deviceMask != mask || deviceInvert != invert)) {
            applied = false;
            if (direction != 0) stop();
        }
        if (reply == Reply.STOP) {
            // H7 的普通停车允许 FAULT=0。确认电机空闲且 EPOCH 已更新即可。
            if (active || deviceEpoch == stopEpoch) throw new IOException("小车未确认停车");
            stopping = false;
        } else if (stopping || stopRequested) {
            // 停车前在途的旧应答不能解锁方向键。
            return;
        } else if (direction != 0 && (deviceEpoch != epoch ||
                (active && (deviceKey != direction || deviceLevel != level)))) {
            stop();
            listener.event("notice", "运动会话已结束，请松手后重新操作。");
            return;
        } else if (direction == 0 && active) {
            stop();
            return;
        }
        epoch = deviceEpoch;
        listener.event("phase", direction != 0 ? (active ? "moving" : "pressed") :
                (applied ? "ready" : "calibrate"));
    }

    private void read(InputStream input) {
        byte[] bytes = new byte[256];
        try {
            while (!closed) {
                int length = input.read(bytes);
                if (length < 0) throw new IOException("蓝牙连接已断开");
                if (length > 0 && !received.offer(Arrays.copyOf(bytes, length))) {
                    throw new IOException("小车回读数据过多");
                }
            }
        } catch (IOException error) {
            readError = error;
        }
    }

    private void feed(byte[] bytes) throws IOException {
        for (byte item : bytes) {
            int b = item & 255;
            if (b == '\n') {
                String complete = line.toString();
                line.setLength(0);
                receive(complete);
            } else if (b != '\r') {
                if (b < 32 || b > 126 || line.length() >= 180) throw new IOException("小车返回了异常数据");
                line.append((char)b);
            }
        }
    }

    private void write(OutputStream output, String command) throws IOException {
        ioDeadline = now() + TOUCH_TIMEOUT_MS;
        try {
            output.write(command.getBytes(StandardCharsets.US_ASCII));
            output.flush();
        } finally {
            ioDeadline = 0;
        }
    }

    @Override public void run() {
        ScheduledExecutorService guard = Executors.newSingleThreadScheduledExecutor();
        guard.scheduleAtFixedRate(() -> {
            long deadline = ioDeadline;
            if (!closed && deadline != 0 && now() >= deadline && ioDeadline == deadline) {
                timedOut = true;
                close();
            }
        }, 50, 50, TimeUnit.MILLISECONDS);
        try {
            if (closed) return;
            ioDeadline = now() + 10000;
            link.connect();
            ioDeadline = 0;
            if (closed) return;
            OutputStream output = link.output();
            InputStream input = link.input();
            Thread reader = new Thread(() -> read(input), "h7-spp-rx");
            reader.setDaemon(true);
            reader.start();
            write(output, request(Reply.PONG, "~ping arm\nping", now()));
            while (!closed) {
                if (readError != null) throw readError;
                String command = next(now());
                if (command != null) {
                    write(output, command);
                    // 断开请求由工作线程先送出停车字节，再关闭套接字。
                    synchronized (this) { if (disconnecting && command.equals("~")) break; }
                }
                byte[] a = received.poll(5, TimeUnit.MILLISECONDS);
                if (a != null) feed(a);
            }
        } catch (IOException | InterruptedException error) {
            if (!closed) listener.event("notice", error.getMessage() == null ? "蓝牙连接失败" : error.getMessage());
        } finally {
            if (timedOut) listener.event("notice", "蓝牙通信超时，连接已关闭。");
            guard.shutdownNow();
            close();
            listener.event("disconnected", "");
        }
    }
}
