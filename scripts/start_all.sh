#!/bin/bash

sudo docker compose down

sudo docker compose up -d

sudo docker compose ps

sudo docker compose exec ros2 /bin/bash
