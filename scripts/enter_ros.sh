#!/bin/bash

SERVICE_NAME="ros2"

if [ "$(sudo docker compose ps -q "${SERVICE_NAME}")" ]; then
  echo "Entering ${SERVICE_NAME}."
  sudo docker compose exec "${SERVICE_NAME}" /bin/bash
else
  echo "${SERVICE_NAME} is not running."
  exit 1
fi
