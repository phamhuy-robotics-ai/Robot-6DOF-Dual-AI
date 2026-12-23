using System.Collections.Generic;
using UnityEngine;

namespace HuyRobotics.Sim
{
    [RequireComponent(typeof(BoxCollider))]
    public sealed class SortingBinSensor : MonoBehaviour
    {
        [SerializeField] private BlockShape acceptedShape;
        [SerializeField] private BoxCollider sensor;
        private readonly Dictionary<Collider, BlockEntity> occupants = new Dictionary<Collider, BlockEntity>();
        private readonly HashSet<BlockEntity> counted = new HashSet<BlockEntity>();

        public BlockShape AcceptedShape => acceptedShape;
        public BoxCollider Sensor => sensor;
        public int Correct { get; private set; }
        public int Incorrect { get; private set; }

        public void Configure(BlockShape shape)
        {
            acceptedShape = shape;
            sensor = GetComponent<BoxCollider>();
            sensor.isTrigger = true;
            sensor.size = new Vector3(RobotConfig.BinSize - 0.004f, 0.068f, RobotConfig.BinSize - 0.004f);
        }

        public void ResetCounts()
        {
            occupants.Clear();
            counted.Clear();
            Correct = Incorrect = 0;
        }

        private void OnDisable() => occupants.Clear();
        private void OnTriggerEnter(Collider other) => Observe(other);
        private void OnTriggerStay(Collider other) => Observe(other);
        private void OnTriggerExit(Collider other) => occupants.Remove(other);

        private void Observe(Collider other)
        {
            if (other == null || other.attachedRigidbody == null) return;
            if (!occupants.TryGetValue(other, out BlockEntity block))
            {
                if (!other.attachedRigidbody.TryGetComponent(out block)) return;
                occupants[other] = block;
            }
            if (block == null || block.IsHeld || other.attachedRigidbody.isKinematic) return;
            if (block.transform.position.y > RobotConfig.BinFloor + block.Size.y / 2 + 0.004f) return;
            Vector3 point = sensor.transform.InverseTransformPoint(block.transform.position) - sensor.center;
            if (Mathf.Abs(point.x) > sensor.size.x / 2 || Mathf.Abs(point.z) > sensor.size.z / 2) return;
            if (!counted.Add(block)) return;
            if (block.Shape == acceptedShape) Correct++;
            else Incorrect++;
        }
    }
}
