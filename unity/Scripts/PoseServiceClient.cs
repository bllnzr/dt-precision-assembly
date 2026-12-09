using System;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;

/// <summary>
/// TCP client for the camera pose service (pose_service/pose_service.py).
/// A background task repeatedly sends "get pose" and caches the latest JSON reply;
/// getpose() returns that cached reply immediately, without blocking Unity's main thread.
/// Note: until a new reply arrives, getpose() keeps returning the previous pose.
/// </summary>
public class PoseServiceClient : MonoBehaviour
{
    [Header("TCP Settings")]
    [SerializeField] private string ipAddress = "127.0.0.1";
    [SerializeField] private int port = 5000;

    [Header("Timing")]
    [SerializeField] private int poseRefreshMilliseconds = 50;
    [SerializeField] private int reconnectDelayMilliseconds = 1000;
    [SerializeField] private int connectTimeoutMilliseconds = 3000;
    [SerializeField] private int responseTimeoutMilliseconds = 1000;

    private TcpClient client;
    private NetworkStream stream;

    private CancellationTokenSource cancellation;
    private Task tcpTask;

    // Prevents multiple commands from using the same TCP stream simultaneously.
    private readonly SemaphoreSlim ioLock = new SemaphoreSlim(1, 1);
    private readonly SemaphoreSlim connectLock = new SemaphoreSlim(1, 1);
    private readonly object connectionLock = new object();

    // Access this using Volatile.Read/Write because it is updated
    // by the TCP task and read by Unity's main thread.
    private string cachedPose = "null";

    private bool isTaskRunning;

    private void Start()
    {
        cancellation = new CancellationTokenSource();

        // Run the entire connection/read loop away from Unity's main thread.
        tcpTask = Task.Run(
            () => TcpLoopAsync(cancellation.Token),
            cancellation.Token
        );
    }

    /// <summary>
    /// Connects to the pose provider without blocking Unity's main thread.
    /// The class name and original public method are preserved.
    /// </summary>
    public async Task ControllerAsync(string targetIpAddress, int targetPort)
    {
        if (cancellation == null)
            cancellation = new CancellationTokenSource();

        await ConnectAsync(
            targetIpAddress,
            targetPort,
            cancellation.Token
        );
    }

    private async Task TcpLoopAsync(CancellationToken token)
    {
        while (!token.IsCancellationRequested)
        {
            try
            {
                if (!IsConnected(GetClient()))
                {
                    await ConnectAsync(ipAddress, port, token);
                }

                await UpdatePoseAsync(token);

                await Task.Delay(
                    poseRefreshMilliseconds,
                    token
                );
            }
            catch (OperationCanceledException)
            {
                // Normal when the object is destroyed or application closes.
                break;
            }
            catch (Exception exception)
            {
                Debug.LogWarning(
                    "CAM pose TCP error: " + exception.Message
                );

                ClearConnection();

                try
                {
                    await Task.Delay(
                        reconnectDelayMilliseconds,
                        token
                    );
                }
                catch (OperationCanceledException)
                {
                    break;
                }
            }
        }
    }

    private async Task ConnectAsync(
        string targetIpAddress,
        int targetPort,
        CancellationToken token
    )
    {
        await connectLock.WaitAsync(token);

        try
        {
            if (IsConnected(GetClient()))
                return;

            isTaskRunning = true;

            ClearConnection();

       //     Debug.Log("Connecting to CAM pose provider...");

            TcpClient newClient = new TcpClient();

            try
            {
                Task connectTask = newClient.ConnectAsync(
                    targetIpAddress,
                    targetPort
                );

                Task timeoutTask = Task.Delay(
                    connectTimeoutMilliseconds,
                    token
                );

                Task completedTask = await Task.WhenAny(
                    connectTask,
                    timeoutTask
                );

                if (completedTask != connectTask)
                {
                    newClient.Close();

                    token.ThrowIfCancellationRequested();

                    throw new TimeoutException(
                        "CAM pose connection timed out."
                    );
                }

                // Propagates any exception from ConnectAsync.
                await connectTask;

                NetworkStream newStream = newClient.GetStream();

                lock (connectionLock)
                {
                    client = newClient;
                    stream = newStream;
                }

                Debug.Log("Connected to CAM pose provider.");
            }
            catch
            {
                newClient.Close();
                throw;
            }
        }
        finally
        {
            isTaskRunning = false;
            connectLock.Release();
        }
    }

    /// <summary>
    /// Requests a new pose and stores the response in cachedPose.
    /// Only the background TCP loop calls this.
    /// </summary>
    private async Task UpdatePoseAsync(CancellationToken token)
    {
        await ioLock.WaitAsync(token);

        try
        {
            NetworkStream currentStream = GetStream();

            if (currentStream == null)
                throw new InvalidOperationException(
                    "TCP stream is not connected."
                );

            byte[] command = Encoding.ASCII.GetBytes("get pose");

            await currentStream.WriteAsync(
                command,
                0,
                command.Length,
                token
            );

            byte[] responseBuffer = new byte[1256];

            Task<int> readTask = currentStream.ReadAsync(
                responseBuffer,
                0,
                responseBuffer.Length,
                token
            );

            Task timeoutTask = Task.Delay(
                responseTimeoutMilliseconds,
                token
            );

            Task completedTask = await Task.WhenAny(
                readTask,
                timeoutTask
            );

            if (completedTask != readTask)
            {
                token.ThrowIfCancellationRequested();

                throw new TimeoutException(
                    "CAM pose response timed out."
                );
            }

            int bytesRead = await readTask;

            if (bytesRead == 0)
            {
                throw new SocketException(
                    (int)SocketError.ConnectionReset
                );
            }

            string newPose = Encoding.ASCII
                .GetString(responseBuffer, 0, bytesRead)
                .Trim();

            if (!string.IsNullOrEmpty(newPose))
            {
                Volatile.Write(ref cachedPose, newPose);
            }
        }
        finally
        {
            ioLock.Release();
        }
    }

    /// <summary>
    /// Returns immediately. No TCP read or write happens here.
    /// </summary>
    public string getpose()
    {
        return Volatile.Read(ref cachedPose);
    }

    /// <summary>
    /// Sends an additional command asynchronously.
    /// This method returns immediately.
    /// </summary>
    public void SendCommand(string command)
    {
        if (string.IsNullOrEmpty(command))
            return;

        CancellationToken token = cancellation != null
            ? cancellation.Token
            : CancellationToken.None;

        _ = SendCommandAsync(command, token);
    }

    private async Task SendCommandAsync(
        string command,
        CancellationToken token
    )
    {
        try
        {
            await ioLock.WaitAsync(token);

            try
            {
                NetworkStream currentStream = GetStream();

                if (currentStream == null)
                    return;

                byte[] data = Encoding.ASCII.GetBytes(command);

                await currentStream.WriteAsync(
                    data,
                    0,
                    data.Length,
                    token
                );
            }
            finally
            {
                ioLock.Release();
            }
        }
        catch (OperationCanceledException)
        {
            // Object is shutting down.
        }
        catch (Exception exception)
        {
            Debug.LogWarning(
                "CAM pose write error: " + exception.Message
            );

            ClearConnection();
        }
    }

    /// <summary>
    /// Preserved for compatibility. It returns the cached response and does
    /// not perform a blocking NetworkStream.Read.
    /// </summary>
    public string ReceiveResponse()
    {
        return Volatile.Read(ref cachedPose);
    }

    public void CloseConnection()
    {
        ClearConnection();
    }

    private TcpClient GetClient()
    {
        lock (connectionLock)
        {
            return client;
        }
    }

    private NetworkStream GetStream()
    {
        lock (connectionLock)
        {
            return stream;
        }
    }

    private void ClearConnection()
    {
        lock (connectionLock)
        {
            try
            {
                stream?.Close();
            }
            catch
            {
                // Connection is already dead.
            }

            try
            {
                client?.Close();
            }
            catch
            {
                // Connection is already dead.
            }

            stream = null;
            client = null;
        }
    }

    public static bool IsConnected(TcpClient tcpClient)
    {
        if (tcpClient == null || !tcpClient.Connected)
            return false;

        try
        {
            Socket socket = tcpClient.Client;

            bool readable = socket.Poll(
                0,
                SelectMode.SelectRead
            );

            if (readable && socket.Available == 0)
                return false;

            return true;
        }
        catch (SocketException)
        {
            return false;
        }
        catch (ObjectDisposedException)
        {
            return false;
        }
    }

    private void OnDestroy()
    {
        cancellation?.Cancel();

        // Closing the stream also releases any pending network read.
        ClearConnection();

        cancellation?.Dispose();
        cancellation = null;

        ioLock.Dispose();
        connectLock.Dispose();
    }
}