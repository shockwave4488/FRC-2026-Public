package frc4488.lib.autonomous.choreo;

import com.google.gson.Gson;
import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public class ChoreoProject {

  private static JsonObject readTrajectory(Path file) throws IOException {
    try {
      return new Gson().fromJson(Files.readString(file), JsonObject.class);
    } catch (JsonParseException e) {
      throw new IOException("Failed to parse " + file.getFileName(), e);
    }
  }

  private final Path project;
  private final Path folder;
  private final Map<String, ChoreoTrajectory> trajectories;

  /**
   * @param project A path to the .chor file, NOT the containing folder
   */
  public ChoreoProject(Path project) throws IOException {
    this.project = project.toAbsolutePath();
    this.folder = this.project.getParent();
    this.trajectories = new HashMap<>();
  }

  private Path getTrajectoryPath(String name) {
    return folder.resolve(name + ".traj");
  }

  public ChoreoTrajectory createTrajectory(String name, String templateName) throws IOException {
    if (name.contains(",")) {
      throw new IllegalArgumentException("Trajectory names cannot include commas");
    }
    ChoreoTrajectory trajectory =
        new ChoreoTrajectory(
            name, getTrajectoryPath(name), getTrajectory(templateName).getJson().deepCopy());
    trajectories.put(name, trajectory);
    return trajectory;
  }

  public ChoreoTrajectory getTrajectory(String name) throws IOException {
    if (trajectories.containsKey(name)) {
      return trajectories.get(name);
    }

    Path file = getTrajectoryPath(name);
    ChoreoTrajectory trajectory = new ChoreoTrajectory(name, file, readTrajectory(file));
    trajectories.put(name, trajectory);
    return trajectory;
  }

  public void deleteTrajectory(String name) throws IOException {
    trajectories.remove(name);
    Files.delete(getTrajectoryPath(name));
  }

  public void generateAll(String choreoCli) throws IOException {
    trajectories.clear();
    executeGenerator(choreoCli, true, "--all-trajectory");
  }

  public void generateAllInParallel(String choreoCli, int numProcesses) throws IOException {
    generateInParallel(
        choreoCli,
        Files.list(folder)
            .map(path -> path.getFileName().toString())
            .filter(name -> name.endsWith(".traj"))
            .map(name -> name.substring(0, name.length() - ".traj".length()))
            .toList(),
        numProcesses);
  }

  public void generate(String choreoCli, String name) throws IOException {
    trajectories.remove(name);
    executeGenerator(choreoCli, true, "--trajectory", name);
  }

  public void generateInParallel(String choreoCli, List<String> names, int numProcesses)
      throws IOException {
    trajectories.keySet().removeAll(names);

    int numPerProcess = (int) Math.ceil((double) names.size() / numProcesses);

    List<Process> processes = new ArrayList<>();
    for (int i = 0; i < numProcesses; i++) {
      StringBuilder trajectoriesSubset = new StringBuilder();
      for (int trajectory = i * numPerProcess;
          trajectory < (i + 1) * numPerProcess && trajectory < names.size();
          trajectory++) {
        trajectoriesSubset.append(names.get(trajectory));
        trajectoriesSubset.append(',');
      }
      if (trajectoriesSubset.isEmpty()) {
        continue;
      }
      trajectoriesSubset.deleteCharAt(trajectoriesSubset.length() - 1);
      processes.add(
          executeGenerator(choreoCli, false, "--trajectory", trajectoriesSubset.toString()));
    }

    while (!processes.isEmpty()) {
      System.out.println("# of Choreo generation processes running: " + processes.size());
      try {
        Thread.sleep(1000);
      } catch (InterruptedException e) {
        processes.forEach(Process::destroy);
        Thread.currentThread().interrupt();
        return;
      }
      processes.removeIf(process -> !process.isAlive());
    }
  }

  private Process executeGenerator(String choreoCli, boolean wait, String... additionalArgs)
      throws IOException {
    List<String> args = new ArrayList<>(List.of(choreoCli, "--chor", project.toString()));
    for (String arg : additionalArgs) {
      args.add(arg);
    }
    args.add("--generate");

    ProcessBuilder builder = new ProcessBuilder(args);
    builder.redirectOutput(ProcessBuilder.Redirect.DISCARD);
    builder.redirectError(ProcessBuilder.Redirect.DISCARD);
    Process process = builder.start();

    if (wait) {
      try {
        process.waitFor();
      } catch (InterruptedException e) {
        process.destroy();
        Thread.currentThread().interrupt();
      }
    }

    return process;
  }
}
