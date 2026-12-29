package frc4488.lib.hardwareio;

import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTable;

public class LimelightIOReal extends LimelightIO {

  private final DoubleSubscriber tx, ty, ta, ts, tpa, tv, getpipe;
  private final DoubleArraySubscriber targetpose_cameraspace;
  private final IntegerSubscriber tid;

  public LimelightIOReal(String name, NetworkTable table) {
    super(name);
    tx = table.getDoubleTopic("tx").subscribe(0);
    ty = table.getDoubleTopic("ty").subscribe(0.0);
    ta = table.getDoubleTopic("ta").subscribe(0.0);
    ts = table.getDoubleTopic("ts").subscribe(0.0);
    tid = table.getIntegerTopic("tid").subscribe(-1);
    targetpose_cameraspace =
        table
            .getDoubleArrayTopic("targetpose_cameraspace")
            .subscribe(new double[] {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    tpa = table.getDoubleTopic("tpa").subscribe(0);
    tv = table.getDoubleTopic("tv").subscribe(0.0);
    getpipe = table.getDoubleTopic("getpipe").subscribe(0.0);
  }

  public void updateInputs() {
    inputs.x = tx.get();
    inputs.y = ty.get();
    inputs.area = ta.get();
    inputs.skew = ts.get();
    inputs.id = (int) tid.get();
    inputs.camtran = targetpose_cameraspace.get();
    // Not a real ambiguity topic
    inputs.ambiguity = tpa.get();
    inputs.hasTarget = tv.get();
    inputs.currentPipe = getpipe.get();
    super.updateInputs();
  }

  @Override
  public void setHeartbeatUpdate(double value) {
    inputs.lastHeartbeatUpdate = value;
  }
}
