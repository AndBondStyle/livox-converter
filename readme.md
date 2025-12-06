0. Clone this repo
0. `docker compose pull`
0. `docker compose up -d`
0. `docker compose exec ros bash`
0. `apt update && apt install -y wget python3-pip python3-venv`
0. `wget -O /usr/bin/mcap "https://github.com/foxglove/mcap/releases/download/releases%2Fmcap-cli%2Fv0.0.57/mcap-linux-$(dpkg --print-architecture)" && chmod +x /usr/bin/mcap`
0. `make build`
0. `python3 -m venv venv --system-site-packages`
0. `source venv/bin/activate`
0. `python3 livox_pc2_to_custom.py -i <input-mcap-path>`
0. TODO: Merge output mcap file with original to preserve other topics
