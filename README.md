# Pimoroni Pico-LiPo Shim with various Pimoroni Displays

## Project Description



## Project Structure



### CLion Configuration

+ Go to `File->Settings->Build, Execution, Deployment->CMake`

+ Click on `+` to add `Debug` profile

+ In the `Environment` seciton add

  ```text
  PICO_EXTRAS_PATH=/home/damir/Documents/learn/arduino-avr-raspberrypi-teensy/raspberrypi-pico/pico-extras;PICO_SDK_PATH=/home/damir/Documents/learn/arduino-avr-raspberrypi-teensy/raspberrypi-pico/pico-sdk
  ```

+ Click again on `+` to add `Release` profile

+ In the `Environment` seciton add

  ```text
  PICO_EXTRAS_PATH=/home/damir/Documents/learn/arduino-avr-raspberrypi-teensy/raspberrypi-pico/pico-extras;PICO_SDK_PATH=/home/damir/Documents/learn/arduino-avr-raspberrypi-teensy/raspberrypi-pico/pico-sdk
  ```

## Generate a timezone CSV

Run the Python script from the project directory to read `/usr/share/zoneinfo`
and write `zones.csv` in the current directory:

```sh
python3 resources/zoneinfo_to_csv.py
```

You can select a different zoneinfo directory or output file with
`--zoneinfo-dir` and `--output`. Each CSV row contains a location in
`Continent/City` form and its timezone string. Nested directories use their
immediate directory name as the location's first component, and symlinked
timezone files are read through their links.
Rows are sorted as complete CSV records using the system `sort` command and the
environment's locale. The script uses `sort -z` so multiline CSV fields remain
part of one record; the `sort` implementation must support `-z`.
CSV record endings use the operating system's default line ending; embedded
line endings in timezone strings are preserved. Git can normalize line endings
on commit and check them out for the configured platform when its
`core.autocrlf` setting or attributes request that behavior.

Zoneinfo entries on typical Linux systems are binary TZif files rather than
plain text. For TZif v2, v3, and v4 files, the script writes the POSIX timezone
string from the file's footer; that footer describes current/future rules and
does not contain the full historical transition data. Non-TZif UTF-8 files are
copied as text verbatim.
