using UnityEngine;

namespace DroneDelivery
{
    public class DeliveryRotor : MonoBehaviour
    {
        public float speed = 1500;
        private PhysicsFlightController flight;
        private int rotorIndex;

        public void ConfigurePhysics(PhysicsFlightController controller, int index)
        {
            flight = controller;
            rotorIndex = index;
        }

        private void Update()
        {
            float degreesPerSecond = flight != null && flight.Initialized
                ? -flight.Settings.rotorSigns[rotorIndex] * flight.MotorSpeeds[rotorIndex] * Mathf.Rad2Deg : speed;
            transform.Rotate(0, degreesPerSecond * Time.deltaTime, 0, Space.Self);
        }
    }
}
