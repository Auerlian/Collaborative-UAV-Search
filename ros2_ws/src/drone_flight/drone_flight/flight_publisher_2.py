from drone_flight.flight_publisher import DroneFlight, run_drone_flight


def main(args=None):
    run_drone_flight(drone_id=2, args=args)


if __name__ == '__main__':
    main()
