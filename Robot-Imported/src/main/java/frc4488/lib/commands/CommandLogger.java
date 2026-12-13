package frc4488.lib.commands;

import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

import frc4488.lib.logging.LogManager;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;

public final class CommandLogger implements TelemetryLoggable, AutoCloseable {
  static class CommandTreeNode {
    private final Supplier<String> name;
    private final List<CommandTreeNode> children = new ArrayList<>();
    private Optional<CommandTreeNode> parent = Optional.empty();
    private boolean excluded = false;

    public CommandTreeNode(Supplier<String> commandName) {
      name = commandName;
    }

    public void addChild(CommandTreeNode commandNode) {
      children.add(commandNode);
    }

    public void setParent(CommandTreeNode commandNode) {
      commandNode.addChild(this);
      parent = Optional.of(commandNode);
    }

    public boolean hasAncestor(CommandTreeNode commandNode) {
      return getParent()
          .map(cmd -> (cmd != commandNode) ? cmd.hasAncestor(commandNode) : true)
          .orElse(this == commandNode);
    }

    public Optional<CommandTreeNode> getParent() {
      return parent;
    }

    public List<CommandTreeNode> getChildren() {
      return children;
    }

    public boolean isRoot() {
      return parent.isEmpty();
    }

    public boolean isLeaf() {
      return children.isEmpty();
    }

    public boolean isExcluded() {
      return excluded;
    }

    public String getName() {
      return parent.map(cmd -> cmd.getName() + " -> ").orElse("") + name.get();
    }

    public void exclude() {
      excluded = true;
      children.forEach(CommandTreeNode::exclude);
    }
  }

  private static CommandLogger instance;

  /** Returns the CommandLogger singleton. */
  @SuppressFBWarnings("MS_EXPOSE_REP")
  public static synchronized CommandLogger getInstance() {
    if (instance == null) {
      instance = new CommandLogger();
    }
    return instance;
  }

  private final TunableBoolean enabled = Tunables.addBoolean("CommandLogger/Enabled", true);
  private final Map<Command, CommandTreeNode> commandNodes = new HashMap<>();
  private final Set<CommandTreeNode> runningLeafCommands = new HashSet<>();
  private String[] loggedNames = new String[0];

  private CommandLogger() {
    CommandScheduler.getInstance().onCommandExecute(this::logCommand);
  }

  public void setLoggerTrackable(LogManager logger) {
    logger
        .getLogFile("CommandLogger")
        .addTracker("Running", () -> String.join(",", loggedNames), 4);
  }

  public void excludeCommand(Command command) {
    getTreeNode(command).exclude();
  }

  /**
   * Adds a {@link LogCommand} to the current set of running commands. Since the running commands
   * are periodically refreshed, this method must be called every cycle while the command is
   * running.
   */
  void logCommand(LogCommand command) {
    if (enabled.get()) {
      logCommand(command.getTreeNode());
    }
  }

  private void logCommand(Command command) {
    if (enabled.get()) {
      // Handle the case a LogCommand is seen by the scheduler, such as due to a ProxyCommand.
      if (!(command instanceof LogCommand)) {
        logCommand(getTreeNode(command));
      }
    }
  }

  private void logCommand(CommandTreeNode command) {
    if (command.isLeaf()) {
      Optional<CommandTreeNode> curAncestor = Optional.of(command);
      do {
        if (!curAncestor.get().isExcluded()) {
          runningLeafCommands.add(curAncestor.get());
          break;
        }
        curAncestor = curAncestor.get().getParent();
      } while (curAncestor.isPresent());
    }
  }

  CommandTreeNode getTreeNode(Command command) {
    CommandTreeNode commandNode = commandNodes.get(command);
    if (commandNode == null) {
      commandNode = new CommandTreeNode(command::getName);
      commandNodes.put(command, commandNode);
    }
    return commandNode;
  }

  @Override
  public void close() {
    enabled.set(false);
  }

  /**
   * Constructs a list of names of the logged commands and clears the previous iteration of running
   * commands. Intended to be called after the CommandScheduler runs in {@link
   * frc4488.robot.Robot#robotPeriodic() robotPeriodic()}.
   */
  public void update() {
    if (enabled.get()) {
      loggedNames =
          runningLeafCommands.stream().map(CommandTreeNode::getName).toArray(String[]::new);
      runningLeafCommands.clear();
      logTo(Telemetry.getTable("CommandLogger"));
    }
  }

  @Override
  public void logTo(TelemetryTable table) {
    table.log("Names", loggedNames);
  }
}
