from acc.models.vehicle import EgoVehicle

def test_vehicle_step():
    car = EgoVehicle(dt=0.1)
    x0 = car.x.copy()
    car.step(1.0)
    assert car.x.shape == x0.shape
