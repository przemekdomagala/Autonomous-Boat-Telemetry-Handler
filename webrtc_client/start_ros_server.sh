#!/bin/bash
cd "$(dirname "$0")/.."
source env_setup.sh
cd webrtc_client
export PATH="/home/przemek/.nvm/versions/node/v22.16.0/bin:$PATH"
exec npm start
