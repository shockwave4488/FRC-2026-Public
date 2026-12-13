# PhotonVision Camera Calibration

## Camera Calibration
- PhotonVision Calibration Docs can be found [here](https://docs.photonvision.org/en/latest/docs/calibration/calibration.html)
- Navigate to `photonvision.local:5800`

### Tips for Calibrating
- Take a lot of varying pictures (different angle, different exposure, different rotation (up to 45 degrees) ,- anything as long as it still recognizes it)
- Move board, not camera
- Proper Recognition of Apriltags have red outlines of the april tags
- Cover entire camera FoV with multicolored markings from recognized april tags
- a few close up does not hurt

### Camera Input Optimizations[+](https://docs.photonvision.org/en/latest/docs/pipelines/input.html)

### Renaming A Camera
In the `Dashboard` UI there is a edit button next to the camera name. More in depth can be found [here](https://docs.photonvision.org/en/latest/docs/quick-start/quick-configure.html) under `Team Number`

![](https://docs.photonvision.org/en/latest/_images/editCameraName.png)


## Importing & Exporting 
In the `Camera` UI for PhotonVision, there is a option to Import & Export existing calibration.
Add the exported preferences to the `PhotonCalibrationPreferences` folder in preferences of 2025 for each camera, named after the camera it came from.

![](https://docs.photonvision.org/en/latest/_images/cal-details.png)

## Getting Target Data
PhotonDocs Example Code: [v2025.1.1](https://docs.photonvision.org/en/v2025.1.1/docs/programming/photonlib/getting-target-data.html)

Preferences Setup Example
```
"PhotonVisionConstants": [
	{
		"Name": "PhotonVision-back",
		"Position": {
			"X": 0 // <-- placeholder ,
			"Y": 0 // <-- placeholder ,
			"Z": 0 // <-- placeholder ,
			"Roll": 0 // <-- placeholder ,
			"Pitch": 0 // <-- placeholder ,
			"Yaw": 0 // <-- placeholder
		}
	}
```
![pref example](photonPreferencesExamplev2.png)

## Using Target Data
PhotonDocs Example Code: [v2025.1.1](https://docs.photonvision.org/en/v2025.1.1/docs/programming/photonlib/using-target-data.html)

## How to set up AprilTag Field & PhotonPoseEstimator
PhotonDocs Example Code: [v2025.1.1](https://docs.photonvision.org/en/v2025.1.1/docs/programming/photonlib/robot-pose-estimator.html)

## Pipeline Index Changing & Getting Latency
PhotonDocs Example Code: [v2025.1.1](https://docs.photonvision.org/en/v2025.1.1/docs/programming/photonlib/driver-mode-pipeline-index.html)

