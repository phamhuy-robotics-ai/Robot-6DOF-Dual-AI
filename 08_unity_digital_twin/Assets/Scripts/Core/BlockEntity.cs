using UnityEngine;

namespace HuyRobotics.Sim
{
    [RequireComponent(typeof(Rigidbody))]
    public sealed class BlockEntity : MonoBehaviour
    {
        [SerializeField] private BlockShape shape;
        [SerializeField] private BlockColor color;
        [SerializeField] private Vector3 size;
        [SerializeField] private Rigidbody body;

        public BlockShape Shape => shape;
        public BlockColor Color => color;
        public Vector3 Size => size;
        public Rigidbody Body => body;
        public bool IsHeld { get; private set; }

        internal void Configure(BlockShape newShape, BlockColor newColor, Vector3 dimensions)
        {
            shape = newShape;
            color = newColor;
            size = dimensions;
            body = GetComponent<Rigidbody>();
            body.mass = 0.025f;
            body.collisionDetectionMode = CollisionDetectionMode.ContinuousSpeculative;
            body.constraints = RigidbodyConstraints.FreezeRotation;
        }

        internal void Hold(Transform grip)
        {
            body.linearVelocity = body.angularVelocity = Vector3.zero;
            body.isKinematic = true;
            body.useGravity = false;
            transform.SetParent(grip, true);
            IsHeld = true;
        }

        internal void Release(Transform blocksRoot)
        {
            transform.SetParent(blocksRoot, true);
            body.position = transform.position;
            body.rotation = transform.rotation;
            body.isKinematic = false;
            body.useGravity = true;
            body.linearVelocity = body.angularVelocity = Vector3.zero;
            IsHeld = false;
        }
    }
}
