# Security

Report sensitive firmware or dashboard issues privately through the [repository Security tab](https://github.com/adithyadilum/esp32-flight-controller/security) if private reporting is enabled. If it is unavailable, contact a maintainer privately and include the affected revision, firmware target, and impact. Keep credentials and sensitive details out of public issues and pull requests.

Copy the example Wi-Fi and Firebase headers to local settings files before adding any credentials. If a password or token enters Git history, replace it at the provider. Removing it from the current files leaves the earlier commit accessible.

The ground-test dashboard has unauthenticated HTTP controls. Use it on a private bench network with no port forwarding. See the [dashboard setup](tools/README.md).
