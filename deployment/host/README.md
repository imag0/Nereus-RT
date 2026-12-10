# Start NEREUS RT v1.1.0

NEREUS RT is an offline maritime simulator and a conditionally qualified research prototype for the audited simulator profiles.

## Launch from this folder

On Windows x86-64 with PowerShell, run:

~~~powershell
powershell -NoProfile -File .\launch_demo.ps1
~~~

If PowerShell specifically blocks the downloaded script, review its contents and use Unblock-File on launch_demo.ps1 before starting it.

On Linux x86-64, run:

~~~sh
./launch_demo.sh
~~~

Then open [the simulator interface](http://127.0.0.1:8090/) in your browser. The demo listens on all local interfaces, so run it on a trusted host or restrict inbound connections with your firewall. Press Ctrl+C in the terminal to stop the supervisor and its workers.

The launchers look for the seven application binaries under `bin/` and load `models/` and `visualization/` from this archive. Keep the directory layout intact. A C++ compiler, Python and an external inference service are unnecessary. Windows uses the system Universal CRT. The Linux executables are statically linked.

Use `-Port 8091` on Windows or `--http-port 8091` on Linux if port 8090 is occupied. From this folder, run `bin\nereus_rt_cli.exe --steps 100` on Windows or `./bin/nereus_rt_cli --steps 100` on Linux for a short headless demonstration.

See [release notes](https://github.com/imag0/Nereus-RT/blob/v1.1.0/RELEASE_NOTES.md), [licence](https://github.com/imag0/Nereus-RT/blob/v1.1.0/LICENSE), [third-party notices](https://github.com/imag0/Nereus-RT/blob/v1.1.0/THIRD_PARTY_NOTICES.md) and [bundled runtime licences](licenses/README.md). [Corresponding v1.1.0 source and build instructions](https://github.com/imag0/Nereus-RT/tree/v1.1.0) · [Public validation evidence](https://github.com/imag0/Nereus-RT/blob/v1.1.0/validation/PUBLIC_EVIDENCE.md)
