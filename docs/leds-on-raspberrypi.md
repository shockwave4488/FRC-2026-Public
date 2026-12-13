## Setting up Raspberry PI to run LEDs

1. Download FRCLibPi: [https://github.com/wpilibsuite/WPILibPi/releases](https://github.com/wpilibsuite/WPILibPi/releases)
2. Use balenaEtcher to install the image onto a micro sd card
3. Insert micro sd card into Raspberry Pi
4. Give power to the Raspberry Pi
5. Connect via ethernet
6. Open [http://wpilibpi.local/](http://wpilibpi.local/)
7. Select "Writable" at the top
8. In Vision Settings, change the team number and remove the default USB camera
9. In Network Settings, change to a static IP with 10.44.88.15 (subnet mask = 255.255.255.0, gateway = 10.44.88.1)
10. In Application, change Vision Application Configuration to "Uploaded Java jar" and upload `LEDs/raspberry_pi/app/build/libs/app-all.jar` (after building)

Notes:
* The default username is `pi` and password is `raspberry`
* You can see a console in Vision Status (must be enabled by the switch in the top right)

## Adding Songs

Context:
* The `.chrp` file is used by the motors to play the song
* The `.wav` file is used by the LEDs in a Fourier transform
    * The file is copied into the Raspberry PI project when it is built

Preparing Files:
1. Find a `.midi` file for the song
2. Get a `.wav` file for the song by either:
    * Musescore + Audacity (results in the LEDs being synced to the `.midi`)
        1. Import the file into a tool like Musescore
        2. Export the file as a `.wav`
            * Note: The more lightweight tool Audacity will also work, but I find that the audio quality is much worse (see the note below)
        3. Import into Audacity and re-export, setting the encoding to either signed PCM or unsigned PCM
    * Youtube Download + Audacity (results in the LEDs being synced to the original audio)
        1. Download the original music via a tool like yt-dlp
        2. Import the file into Audacity
        3. Import the `.midi` file into Audacity
        4. Line up the audio file with the `.midi` file so they are synchronized
        5. Export the audio file as a `.wav`, setting the encoding to either signed PCM or unsigned PCM
    * Note: While the second option results in better audio quality, I haven't done any testing to see if that significantly impacts the LEDs
        * The audio quality of the `.wav` file doesn't affect the actual audio as the `.chrp` file is from the `.midi`, not `.wav`
        * Unless you have a specific reason (like playing the original audio via a computer or editing a recording), I would recommend using Musescore as matching up with the `.midi` (what you actually hear) is more important than matching up with the original audio
3. Open Phoenix Tuner X
4. Use the three lines in the top left to access the "Tools" section
5. Convert the `.midi` file into a `.chrp` file
6. Move the `.midi`, `.wav`, and `.chrp` files into `Robot/src/main/deploy/songs`
    * The `.midi` file isn't needed anymore, but could be useful if you need to change something later

## Developing

### Raspberry PI Code Structure

`LEDCanvas` is an interface for setting LED colors and allows for LED strip manipulation. `LEDStrip` turns an `OutputStream` into an `LEDCanvas` and represents the actual LED strips on the robot. `LEDConcat` can be used to combine two `LEDCanvas`s so it acts like a single strip. `LEDManager` lets you grab specific LEDs and ranges of LEDs and refer to them as an `LEDCanvas` to split up strips. `LEDReverser` reverses the indicies of the LEDs, so the controllers don't have to have both a forward and backward mode. Refer to the `canvas` package for a list of all of the strip management options.

`LEDController`s set the colors on typically a single `LEDCanvas`. These are the individual components of an overall animation, like swipes and fades.

`Mode` adds several `LEDController`s to the `LEDControllerThread`. This represents the overall animation, taking into account all of the LED strips, and is typically only changed on major events like the robot getting enabled. The mode is sent from the robot, where each mode gets a unique 32-bit id and 32-bit argument.

`LEDControllerThread` is the thread that renders all of the registered `LEDController`s at 60 fps. After rendering, all of the `LEDStrip`s (not `LEDCanvas`s) must have their `show()` method called, which is when the colors are actually written to the `OutputStream`s.

### How To Design A New Animation

1. Figure out the individual components of the animation and implement them as an `LEDController`
2. For each `LEDController`, grab the LEDs involved using the `LEDCanvas` system and pass them into it
3. Use the `LEDController`s in a `Mode`, assign the mode an ID by adding it to the map in the `LEDs` class, and refer to it by adding a method in `LEDMode` on the robot