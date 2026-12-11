# Start NEREUS RT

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

On Windows, open **Engineering → Neural inference** for readiness, inference mode, latency, current budget and model paths. The packaged GRIFFITH model uses one seed. If startup reports a missing file or model verification failure, compare the archive against the published SHA-256 checksum and re-extract the full package. The supervisor console records launch and worker exit codes. Install the entire new archive together when upgrading and stop any old instance using the same port.

v1.1.1 starts in **Strategic avoidance** with **ECO enabled** and the **Auto** search profile. The ECO toggle and search profile are independent. Check **Engineering → HELMFISH strategic search** for active reuse. To launch in Route following, use `-NavMode route` on Windows or `--nav-mode route` on Linux. See [HELMFISH ECO](HELMFISH_ECO.md) for eligibility and validation.

Use `-Port 8091` on Windows or `--http-port 8091` on Linux if port 8090 is occupied. From this folder, run `bin\nereus_rt_cli.exe --steps 100` on Windows or `./bin/nereus_rt_cli --steps 100` on Linux for a short headless demonstration.

See [release notes](RELEASE_NOTES.md), [Windows neural IPC troubleshooting](NEREUS_RT_1.1.1_NEURAL_IPC.md), [licence](LICENSE), [third-party notices](THIRD_PARTY_NOTICES.md) and [bundled runtime licences](licenses/README.md). `BUILD-INFO.json` records the source revision and hashes of the packaged files. [v1.1.1 source and build instructions](https://github.com/imag0/Nereus-RT/tree/v1.1.1) · [Validation](https://github.com/imag0/Nereus-RT/blob/v1.1.1/Validations.md#v111-release-validation)
