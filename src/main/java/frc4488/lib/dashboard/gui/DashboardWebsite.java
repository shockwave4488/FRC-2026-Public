package frc4488.lib.dashboard.gui;

import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;
import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import edu.wpi.first.networktables.NetworkTableValue;
import edu.wpi.first.wpilibj.Filesystem;
import frc4488.lib.dashboard.DashboardServer;
import frc4488.lib.logging.LogLevel;
import frc4488.lib.logging.LogManager;
import java.io.ByteArrayOutputStream;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.nio.charset.Charset;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Base64;
import java.util.HashMap;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.msgpack.core.MessagePack;
import org.msgpack.core.MessagePacker;
import org.msgpack.core.MessageUnpacker;

public class DashboardWebsite {

  private static final int RESPONSE_OK = 200;
  private static final int RESPONSE_PAGE_NOT_FOUND = 404;
  private static final Map<String, byte[]> files = new HashMap<>();
  private static final Charset CHARSET = StandardCharsets.UTF_8;
  private static final Pattern INCLUDE_PATTERN = Pattern.compile("/\\*<include ([a-zA-Z/.]+)>\\*/");

  private static byte[] loadFile(String name, boolean processIncludes) {
    if (files.containsKey(name)) {
      return files.get(name);
    }

    String path = Filesystem.getDeployDirectory().getAbsolutePath() + "/friendlydashboard/" + name;
    try (var in = new FileInputStream(path)) {
      byte[] contents = in.readAllBytes();

      if (processIncludes) {
        String contentsStr = new String(contents, CHARSET);
        Matcher matcher = INCLUDE_PATTERN.matcher(contentsStr);
        contentsStr =
            matcher.replaceAll(
                result ->
                    new String(loadFile(result.group(1)), CHARSET)
                        .replace("\\", "\\\\")
                        .replace("$", "\\$"));
        contents = contentsStr.getBytes(CHARSET);
      }

      files.put(name, contents);
    } catch (IOException e) {
      e.printStackTrace();
      files.put(name, "<h1>File failed to load</h1>".getBytes(CHARSET));
    }

    return files.get(name);
  }

  private static byte[] loadFile(String name) {
    return loadFile(name, false);
  }

  static {
    loadFile("index.html", true);
    loadFile("favicon.ico");

    loadFile("images/static.png");

    loadFile("images/icons/fullscreen.svg");
    loadFile("images/icons/debug.svg");
    loadFile("images/icons/packet_protocol.svg");
    loadFile("images/icons/clear_console.svg");
    loadFile("images/icons/comp_view.svg");
    loadFile("images/icons/folder_closed.svg");
    loadFile("images/icons/folder_open.svg");
    loadFile("images/icons/log.svg");

    loadFile("images/fields/2026.png");
    loadFile("images/fields/2025.png");
    loadFile("images/fields/2024.png");
    loadFile("images/fields/2023.png");
    loadFile("images/fields/2022.png");

    loadFile("networktablesclients/nt4.js");
    loadFile("networktablesclients/msgpack/msgpack.js");
  }

  private final DashboardServer server;
  private final HttpServer webServer;
  private final GroupWidget widgets;

  public DashboardWebsite(DashboardServer server) throws IOException {
    this.server = server;

    this.webServer = HttpServer.create(new InetSocketAddress(5808), 0);
    this.webServer.createContext("/", this::handleHttpServerRequest);
    this.webServer.start();

    this.widgets = new GroupWidget(GroupWidget.GroupWidgetDirection.HORIZONTAL, true, true);
  }

  private void handleHttpServerRequest(HttpExchange request) throws IOException {
    server
        .getDashboardLog()
        .println(
            LogLevel.DEBUG,
            "HttpServer "
                + request.getRequestMethod()
                + " Request: "
                + request.getRequestURI().getPath());

    String path = request.getRequestURI().getPath().substring(1);
    if (path.isEmpty()) {
      path = "index.html";
    }

    byte[] response;
    if (path.equals("logs.zip")) {
      request.sendResponseHeaders(RESPONSE_OK, 0);
      server.getLogger().generateZip(request.getResponseBody());
      request.getResponseBody().close();
      return;
    } else if (path.startsWith("logs/")) {
      Path log = LogManager.allLogsPath.resolve(path.substring("logs/".length()));
      if (server.getLogger().isLogFile(log)) { // Security check to prevent ../../<sensitive file>
        server.getLogger().flush(true);
        response = Files.readAllBytes(log);
      } else {
        response = null;
      }
    } else {
      response = files.get(path);
    }
    if (response == null) {
      request.sendResponseHeaders(RESPONSE_PAGE_NOT_FOUND, 0);
      request.getResponseBody().close();
      return;
    }

    String extension = path.substring(path.lastIndexOf('.') + 1);
    String contentType =
        switch (extension) {
          case "html" -> "text/html";
          case "js" -> "text/javascript";
          case "svg" -> "image/svg+xml";
          case "zip" -> "application/zip";
          default -> null;
        };
    if (contentType != null) {
      request.getResponseHeaders().add("Content-Type", contentType);
    }

    request.sendResponseHeaders(RESPONSE_OK, response.length);
    OutputStream out = request.getResponseBody();
    out.write(response);
    out.close();
  }

  public byte[] getFile(String name) {
    byte[] output = files.get(name);
    if (output != null) {
      return output;
    }
    loadFile(name);
    return files.get(name);
  }

  @SuppressFBWarnings("EI_EXPOSE_REP")
  public GroupWidget getWidgets() {
    return widgets;
  }

  public void sendWidgets() {
    try (ByteArrayOutputStream buf = new ByteArrayOutputStream();
        MessagePacker packer = MessagePack.newDefaultPacker(buf); ) {
      widgets.sendWidget(packer);
      packer.flush();
      DashboardServer.TABLE.putValue("Widgets", NetworkTableValue.makeRaw(buf.toByteArray()));
    } catch (IOException e) {
      // Impossible
      e.printStackTrace();
    }
  }

  public Widget getWidget(long id) {
    return widgets.getWidget(id);
  }

  public void handleWidgetPacket(String value) {
    try (MessageUnpacker msg = MessagePack.newDefaultUnpacker(Base64.getDecoder().decode(value))) {
      long id = msg.unpackLong();
      Widget widget = getWidget(id);
      if (widget == null) {
        server
            .getDashboardLog()
            .println(LogLevel.WARN, "Received packet with invalid id '" + id + "'");
      } else {
        widget.handlePacket(msg);
      }
    } catch (IOException e) {
      // Impossible
      e.printStackTrace();
    }
  }
}
