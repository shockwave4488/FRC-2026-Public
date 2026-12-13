# Usage

## Connecting
Use a web browser to open `http://10.44.88.2:5808/`. The robot does not have to be enabled, but it does have to be running. The connection status is displayed next to the title along with the packet protocol status. "Initializing ..." means the dashboard has connected, but the robot code is still starting.

### Packet Protocols
There are two packet protocols. The type "NetworkTable" can lag NT when there are lots of packets. The type "WebSocket" requires an additional connection between the robot and the driver station. Generally, "NetworkTable" is recommend for competitions, while "WebSocket" is recommended for debugging. Since the packet protocol handles the console (among other things), while "[No Packet Protocol]" or "[WebSocket | Disconnected]" is showing, the console is unusable.

## Features

### Widgets
Widgets will have information for the drivers during the games, and will be somewhat hardcoded.

### Table
Table shows all the network tables information. Clicking the checkbox on the left favorites it, causing it to appear on the right. Favorites will be saved between tab reloads, but will not currently sync between computers. You can expand a column by clicking the corresponding arrow in the title. When selecting a row, the value will stop updating to allow you to copy text.

### Console
The console is mainly to help in debugging the robot. Use `Robot.getConsole()` to print messages directly to it. You can also execute actions. When typing spaces, use underscores (_) to prevent emergency stopping the robot. The 'end' button will hit enter for you to prevent disabling.

In the bottom right corner, you can enable debug mode. This prints any messages from `debug` and `debugln` calls, `System.out`, `System.err`, and the logger. Ideally, some basic debug messages should be left in major parts of the robot's code, so that debugging later already has a head start.

The console automatically scrolls down if it is already scrolled to the bottom. If you need to clear out all of the messages, use the clear button in the bottom right.

# Developing

## Structure

The website itself is stored in `deploy/friendlydashboard`, consisting of images, the NT library, the MessagePack library, and most importantly `index.html`. `index.html` is automatically returned when requesting the url without an explicit path. The website is hosted on the robot using an `HttpServer`, managed directly by the `DashboadWebsite` class and indirectly by the `DashboardServer` class (a more general, non-ui specific manager).

### MessagePack
MessagePack is a binary data format that includes type information. It does not contain key names, so the robot and website need to read and write the same amount of data in the same order. (This can get messed up if the dashboard code changes without reloading the tab, usually causing the widgets to fail to appear.)

## Widgets

Widgets are made up of a serializable `Widget` in the Java code, and a deserialized `Widget` in `index.html`. The widgets are encoded in the MessagePack format, and the result is set to the `/Dashboard/Widgets` NT entry (as raw data). This key is hidden in the table as it is large, unreadable, and not particularly useful to look at (no other key is hidden to make debugging the dashboard itself easier). Each widget gets a unique id, which can be used to send packets about specific widgets.

### Creating a Widget

On the robot, simply extend the `Widget` class, providing an implementation for the serializer method `sendData(MessagePacker)`. The constructor expects the name of the widget. In `index.html`, extend `Widget`. The constructor acts as a deserializer, as it takes in an array of data (see below). You also must implement the `build()` method, which creates the HTML tag for the widget and returns it. You will probably need to provide CSS, which is found at the top of the file. Finally, add the widget’s name and corresponding constructor to the `widgetNames` object (the name must match the value passed into the `Widget` constructor in the robot code).

Optionally, override `cleanup()` in `index.html` to detect when the widget is removed to clear things like render loops.

Serializer Example (Java)
```
@Override
protected void sendData(MessagePacker packer) throws IOException {
	packer.packString(someStr);
	packer.packBoolean(someBool);
}
```

Corresponding Deserializer (Javascript)
```
constructor(msg) {
	super(msg); // All widgets have a couple pieces of metadata, automatically handled here
	this.someStr = msg.shift(); // shift removes and returns the first item in the msg array
	this.someBool = msg.shift();
}
```

### Recursive Widgets

The `GroupWidget` simply serializes the contained widgets after it using the widget’s normal serializer:
```
[Widgets Before Group] [{Group Metadata} {Widget Count} {Wigets}] [Widgets After Group]
```
When reading, the `GroupWidget` deserializer reads in more widgets. If you’re making a custom container widget, *make sure to register the parsed child widgets with the widget id map* in `index.html`. You will also need to make sure you *override `getWidget(long)` so the robot can find the widget*.

### The Widget Packet (dashboard -> robot)

When sending widget-specific packets, use `sendPacket(...payload)` in `index.html` and override `handlePacket(MessageUnpacker)`. The `...payload` is packed and encoded in base64.

### Robustness

In case something goes horribly wrong, an interactable widget should always be accessible with only NT, so Shuffleboard can access it. `index.html` doesn’t necessarily need to use it (ex.: the `ButtonWidget` can be triggered by setting the `/running` NT entry or by sending a packet). Ideally, `index.html` should automatically use the NT version if the packet protocol isn't currently connected (use `netTables.isPacketProtocolConnected()`).

## Console Actions

Console actions are sent to the robot via the `ConsoleAction` packet, and messages are returned to the dashboard via the `ConsoleMsg` packet. Additional actions do not need to be registered in `index.html`, as no parsing occurs on the dashboard. Just call `DashboardServer#registerActionHandler`.

## Packet Protocols

Packet protocols must implement the robot’s `PacketProtocol` and extend the website’s `PacketProtocol`. Each packet protocol has a constant name. The packet protocol is switched by sending the `SetPacketProtocol` packet. If there is an exception when creating the packet protocol on the robot’s side, it falls back to the NT packet protocol.

## Logs

The log system uses a combination of packets and HTTP requests. The download buttons request a specific file from the robot’s `HttpServer`, which then returns the data. This lets the website use the `a` tag: `<a download href=...`. Everything else uses the `Logs` (dashboard -> robot) and `LogsResponse` (robot -> dashboard) packets. The first character of these packets indicate an action (load, view, or delete).